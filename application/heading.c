#include "heading.h"
#include "follow_config.h"
#include <math.h>
#include <string.h>

float Heading_Wrap(float x) {
    if(!isfinite(x))return x;
    x=fmodf(x,360.0f);
    if(x>=180.0f)x-=360.0f;
    else if(x< -180.0f)x+=360.0f;
    return x;
}
void Heading_Init(Heading *h,uint32_t now) {
    memset(h,0,sizeof(*h));h->start_tick=now;
}
/* Diagnostic copies are bounded and have no control inputs or IO. */
static void diagnostic_capture(Heading *h,uint32_t now) {
    HeadingDiagnostic *d=&h->diagnostic_live;unsigned i;
    d->tick=now;d->state=h->state;d->raw_tilt_since=h->raw_tilt_since;
    d->raw_pending_ms=h->raw_tilt_pending?(uint32_t)(now-h->raw_tilt_since):0;
    d->last_good_tick=h->tick;d->cal_ms=h->cal_ms;d->total_samples=h->total_samples;
    d->temperature=h->raw.temperature;d->cal_temperature=h->cal_temperature;
    d->yaw=h->yaw;d->rate=h->rate;
    d->flags&=~(HDF_RAW_PENDING|HDF_GRAVITY_VALID);
    if(h->raw_tilt_pending)d->flags|=HDF_RAW_PENDING;
    if(h->gravity_valid)d->flags|=HDF_GRAVITY_VALID;
    for(i=0;i<3;i++) {d->gravity[i]=h->gravity[i];d->bias[i]=h->bias[i];}
}
static void diagnostic_first(Heading *h,uint8_t error,uint32_t now,uint8_t source) {
    HeadingDiagnostic *d=&h->diagnostic_live;
    diagnostic_capture(h,now);d->error=error;d->source=source;
    d->flags&=~(HDF_CACHED_SOURCE|HDF_NO_SAMPLE_SOURCE);
    if(source==2)d->flags|=HDF_CACHED_SOURCE;
    if(source==3)d->flags|=HDF_NO_SAMPLE_SOURCE;
    h->diagnostic_first=*d;h->diagnostic_first.flags|=HDF_FIRST_VALID;
}
static void latch_fault(Heading *h,uint8_t error,uint32_t now,uint8_t source) {
    HeadingFaultSnapshot *f=&h->fault;unsigned i;float n2=0,cosine;
    if(f->valid)return; /* Preserve FIRST failure, including after later IO errors. */
    f->raw=h->raw;f->tick=now;f->error=error;f->source=source;
    f->valid=1;f->accel_norm=-1;f->tilt_deg=-1;
    if(source==3) {diagnostic_first(h,error,now,source);return;}
    for(i=0;i<3;i++) {
        if(!isfinite(f->raw.gyro[i])||!isfinite(f->raw.accel[i]))f->valid=2;
        n2+=f->raw.accel[i]*f->raw.accel[i];
    }
    if(!isfinite(f->raw.temperature))f->valid=2;
    if(!isfinite(n2)||n2<=0) {f->valid=2;diagnostic_first(h,error,now,source);return;}
    f->accel_norm=sqrtf(n2);
    cosine=f->raw.accel[2]/f->accel_norm;
    if(cosine>1.0f)cosine=1.0f;if(cosine< -1.0f)cosine=-1.0f;
    f->tilt_deg=acosf(cosine)*57.2957795f;
    diagnostic_first(h,error,now,source);
}
void Heading_Fail(Heading *h,uint8_t error,uint32_t now) {
    h->diagnostic_live.branch=(uint16_t)(error==HEADING_IO?HDB_IO:
        (error==HEADING_TIMING?HDB_TIMING_FRESH:
         (error==HEADING_TEMPERATURE?HDB_TEMP_OTHER:HDB_RANGE_OTHER)));
    h->diagnostic_live.source=(uint8_t)((h->total_samples||h->seen)?2:3);
    h->diagnostic_live.flags&=~(HDF_CACHED_SOURCE|HDF_NO_SAMPLE_SOURCE);
    h->diagnostic_live.flags|=h->diagnostic_live.source==2?HDF_CACHED_SOURCE:HDF_NO_SAMPLE_SOURCE;
    latch_fault(h,error,now,(h->total_samples||h->seen)?2:3);
    h->state=HEADING_ERROR;h->error=error;h->rate=0;
    h->gyro_range_pending=0;h->gyro_range_since=0;
    diagnostic_capture(h,now);h->diagnostic_live.error=error;
}
static void fail_sample(Heading *h,uint8_t error,uint32_t now,uint16_t branch) {
    h->diagnostic_live.branch=branch;
    latch_fault(h,error,now,1);
    Heading_Fail(h,error,now);
    /* Heading_Fail is also the public cached-sample entry. Restore the more
     * specific current-input observation after its unchanged stop action. */
    h->diagnostic_live.branch=branch;h->diagnostic_live.source=1;
    h->diagnostic_live.flags&=~(HDF_CACHED_SOURCE|HDF_NO_SAMPLE_SOURCE);
}
static void restart_cal(Heading *h,uint8_t reason) {
    h->samples=0;h->cal_ms=0;
    h->gyro_range_pending=0;h->gyro_range_since=0;
    ++h->resets;h->reset_reason=reason;
    memset(h->mean,0,sizeof(h->mean));memset(h->m2,0,sizeof(h->m2));
}
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
static float unit_clamp(float x) {
    return x>1.0f?1.0f:(x< -1.0f?-1.0f:x);
}
static int normalize_gravity(float v[3]) {
    float n2=v[0]*v[0]+v[1]*v[1]+v[2]*v[2],scale;unsigned i;
    if(!isfinite(n2)||n2<0.25f||n2>4.0f)return 0;
    scale=1.0f/sqrtf(n2);
    for(i=0;i<3;i++)v[i]*=scale;
    return 1;
}
static void seed_gravity(Heading *h,const HeadingSample *s,float norm) {
    unsigned i;
    for(i=0;i<3;i++)h->gravity[i]=s->accel[i]/norm;
    h->gravity_valid=(uint8_t)normalize_gravity(h->gravity);
    h->estimated_tilt_deg=h->tilt_deg;
    h->raw_tilt_pending=0;h->raw_tilt_since=0;
}
/* Integrate the native sensor XYZ rates, not the CW-positive heading.rate.
 * Rodrigues preserves tilt under pure yaw (Euler + normalization does not).
 * No allocation, unbounded loops, bias adaptation or automatic reseeding. */
static int handheld_tilt(Heading *h,const HeadingSample *s,float norm,uint32_t dt,uint32_t now) {
    const float radians=0.017453292519943295f,degrees=57.2957795f;
    float w[3],u[3],next[3],acc[3],speed2=0,speed,angle,co,si,dot,innovation;
    float step,t,den,left,right;unsigned i;
    if(!h->gravity_valid||!normalize_gravity(h->gravity)) {h->diagnostic_live.branch=HDB_EST_GRAVITY;return 0;}
    if(!isfinite(h->estimated_tilt_deg)) {h->diagnostic_live.branch=HDB_EST_TILT;return 0;}
    for(i=0;i<3;i++) {
        if(!isfinite(h->bias[i])) {h->diagnostic_live.branch=HDB_EST_BIAS;h->diagnostic_live.axis=(uint8_t)(i+1U);return 0;}
        w[i]=(s->gyro[i]-h->bias[i])*radians;speed2+=w[i]*w[i];
    }
    if(!isfinite(speed2)) {h->diagnostic_live.branch=HDB_EST_RATE;return 0;}
    speed=sqrtf(speed2);
    if(dt&&speed>0.000001f) {
        for(i=0;i<3;i++)u[i]=w[i]/speed;
        angle=speed*(float)dt*0.001f;co=cosf(angle);si=sinf(angle);
        dot=u[0]*h->gravity[0]+u[1]*h->gravity[1]+u[2]*h->gravity[2];
        next[0]=h->gravity[0]*co+(h->gravity[1]*u[2]-h->gravity[2]*u[1])*si+u[0]*dot*(1-co);
        next[1]=h->gravity[1]*co+(h->gravity[2]*u[0]-h->gravity[0]*u[2])*si+u[1]*dot*(1-co);
        next[2]=h->gravity[2]*co+(h->gravity[0]*u[1]-h->gravity[1]*u[0])*si+u[2]*dot*(1-co);
        for(i=0;i<3;i++)h->gravity[i]=next[i];
        if(!normalize_gravity(h->gravity)) {h->diagnostic_live.branch=HDB_EST_PREDICT_NORMALIZE;return 0;}
    }
    /* Gyro-predicted tilt is checked BEFORE any accel correction can mask it. */
    h->estimated_tilt_deg=acosf(unit_clamp(h->gravity[2]))*degrees;
    if(!isfinite(h->estimated_tilt_deg)) {h->diagnostic_live.branch=HDB_EST_TILT;return 0;}
    h->diagnostic_live.predicted_tilt_deg=h->estimated_tilt_deg;
    h->diagnostic_live.flags|=HDF_PREDICTED_VALID;
    if(h->estimated_tilt_deg>HEADING_TILT_LIMIT_DEG||h->tilt_deg>=HEADING_TILT_RAW_HARD_DEG) {
        fail_sample(h,HEADING_TILT,now,(uint16_t)(h->estimated_tilt_deg>HEADING_TILT_LIMIT_DEG?HDB_TILT_PREDICTED:HDB_TILT_RAW_HARD));return 1;
    }
    if(h->tilt_deg>HEADING_TILT_LIMIT_DEG) {
        if(!h->raw_tilt_pending) {h->raw_tilt_pending=1;h->raw_tilt_since=now;}
        if((uint32_t)(now-h->raw_tilt_since)>=HEADING_TILT_RAW_HOLD_MS) {
            fail_sample(h,HEADING_TILT,now,HDB_TILT_RAW_HOLD);return 1;
        }
    } else {h->raw_tilt_pending=0;h->raw_tilt_since=0;}
    /* Confidence gating affects correction only, never the raw fallback guard. */
    if(dt&&norm>=HEADING_TILT_TRUST_MIN&&norm<=HEADING_TILT_TRUST_MAX) {
        h->diagnostic_live.flags|=HDF_CORRECTION_ALLOWED;
        for(i=0;i<3;i++)acc[i]=s->accel[i]/norm;
        dot=unit_clamp(h->gravity[0]*acc[0]+h->gravity[1]*acc[1]+h->gravity[2]*acc[2]);
        innovation=acosf(dot);
        h->diagnostic_live.innovation_deg=innovation*degrees;
        h->diagnostic_live.flags|=HDF_INNOVATION_VALID;
        if(innovation>0.000001f&&innovation*degrees<=HEADING_TILT_INNOVATION_DEG) {
            h->diagnostic_live.flags|=HDF_CORRECTION_USED;
            t=(float)dt/(HEADING_TILT_CORRECTION_MS+(float)dt);
            step=HEADING_TILT_CORRECTION_DPS*radians*(float)dt*0.001f;
            if(t*innovation>step)t=step/innovation;
            den=sinf(innovation);
            left=sinf((1.0f-t)*innovation)/den;right=sinf(t*innovation)/den;
            for(i=0;i<3;i++)h->gravity[i]=left*h->gravity[i]+right*acc[i];
            if(!normalize_gravity(h->gravity)) {h->diagnostic_live.branch=HDB_EST_CORRECT_NORMALIZE;return 0;}
            h->estimated_tilt_deg=acosf(unit_clamp(h->gravity[2]))*degrees;
            if(!isfinite(h->estimated_tilt_deg)) {h->diagnostic_live.branch=HDB_EST_CORRECT_TILT;return 0;}
            h->diagnostic_live.corrected_tilt_deg=h->estimated_tilt_deg;
            h->diagnostic_live.flags|=HDF_CORRECTED_VALID;
            if(h->estimated_tilt_deg>HEADING_TILT_LIMIT_DEG)fail_sample(h,HEADING_TILT,now,HDB_TILT_CORRECTED);
        } else if(innovation*degrees>HEADING_TILT_INNOVATION_DEG) {
            h->diagnostic_live.flags|=HDF_INNOVATION_REJECTED;
        }
    } else if(dt) {h->diagnostic_live.flags|=HDF_NORM_REJECTED;}
    h->diagnostic_live.corrected_tilt_deg=h->estimated_tilt_deg;
    h->diagnostic_live.flags|=HDF_CORRECTED_VALID;
    return 1;
}
#endif
uint8_t Heading_WindowVariance(const Heading *h,float variance[3]) {
    unsigned i;uint8_t mask=0;
    for(i=0;i<3;i++) {
        variance[i]=h->samples?h->m2[i]/(float)h->samples:0;
        if(variance[i]>HEADING_CAL_VARIANCE_MAX)mask|=(uint8_t)(1U<<i);
    }
    return mask;
}
void Heading_CheckFresh(Heading *h,uint32_t now) {
    uint32_t age=h->seen?(uint32_t)(now-h->tick):(uint32_t)(now-h->start_tick);
    uint32_t limit=h->state==HEADING_READY?HEADING_MAX_GAP_MS:100U;
    if(h->state!=HEADING_ERROR&&age>limit)Heading_Fail(h,HEADING_TIMING,now);
}
int Heading_Healthy(const Heading *h,uint32_t now) {
    return h->state==HEADING_READY && h->seen && isfinite(h->yaw)&&isfinite(h->rate)&&
           (uint32_t)(now-h->tick)<=HEADING_MAX_GAP_MS;
}
static void heading_update(Heading *h,const HeadingSample *s,uint32_t now) {
    unsigned i;uint8_t gyro_axis=0;float n2=0,tilt;uint32_t dt=h->seen?(uint32_t)(now-h->tick):0;
    h->raw=*s;++h->total_samples;
    if(h->state==HEADING_ERROR) return; /* Requires explicit IMU=CAL. */
    if(!isfinite(s->temperature)||s->temperature<0||s->temperature>60) {
        fail_sample(h,HEADING_TEMPERATURE,now,(uint16_t)(!isfinite(s->temperature)?HDB_TEMP_NONFINITE:
            (s->temperature<0?HDB_TEMP_LOW:HDB_TEMP_HIGH)));return;
    }
    for(i=0;i<3;i++) {
        if(!isfinite(s->gyro[i])||!isfinite(s->accel[i])||
           fabsf(s->gyro[i])>HEADING_GYRO_HARD_DPS||
           (h->state!=HEADING_READY&&fabsf(s->gyro[i])>HEADING_GYRO_SOFT_DPS)) {
            h->diagnostic_live.axis=(uint8_t)(i+1U);
            fail_sample(h,HEADING_RANGE,now,(uint16_t)(!isfinite(s->gyro[i])?HDB_RANGE_GYRO_NONFINITE:
                (!isfinite(s->accel[i])?HDB_RANGE_ACCEL_NONFINITE:HDB_RANGE_GYRO_X+i)));return;
        }
        /* Horizontal handheld yaw is an operator input. In READY only, Z may
         * use the finite 450..700 interval without starting/continuing the
         * soft hold. X/Y and every chassis axis retain the original hold;
         * the hard limit and calibration checks above still cover all axes. */
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
        if(i<2U&&!gyro_axis&&fabsf(s->gyro[i])>HEADING_GYRO_SOFT_DPS)gyro_axis=(uint8_t)(i+1U);
#else
        if(!gyro_axis&&fabsf(s->gyro[i])>HEADING_GYRO_SOFT_DPS)gyro_axis=(uint8_t)(i+1U);
#endif
        n2+=s->accel[i]*s->accel[i];
    }
    h->temperature=s->temperature;
    h->diagnostic_live.accel_norm_sq=n2;h->diagnostic_live.flags|=HDF_NORM_VALID;
    /* Independent timing/temperature protections remain active. */
if(h->state == HEADING_READY) {
    if(h->seen && dt > HEADING_MAX_GAP_MS) {
        fail_sample(h, HEADING_TIMING, now, HDB_TIMING_SAMPLE_GAP);
        return;
    }

    if(fabsf(h->temperature - h->cal_temperature) > 8.0f) {
        fail_sample(h, HEADING_TEMPERATURE, now, HDB_TEMP_DRIFT);
        return;
    }

    /* A READY sample strictly above50m/s^2 immediately latches a fault. */
    if(!isfinite(n2) ||
       n2 > HEADING_ACCEL_NORM_HARD * HEADING_ACCEL_NORM_HARD) {
        fail_sample(h, HEADING_RANGE, now, HDB_RANGE_NORM_HIGH);
        return;
    }

    /* Only a finite, fresh READY observation can age the guarded-axis candidate.
     * Timing/temperature and the accel hard guard remain independent.
     * Valid rates in the soft interval retain the original yaw/gravity
     * integration; skipping them would lose the actual turn. */
    if(gyro_axis) {
        if(!h->gyro_range_pending) {
            h->gyro_range_pending=1;h->gyro_range_since=now;
        }
        if((uint32_t)(now-h->gyro_range_since)>=HEADING_GYRO_RANGE_HOLD_MS) {
            h->diagnostic_live.axis=gyro_axis;
            fail_sample(h,HEADING_RANGE,now,(uint16_t)(HDB_RANGE_GYRO_HOLD_X+gyro_axis-1U));
            return;
        }
    } else {h->gyro_range_pending=0;h->gyro_range_since=0;}
}

if(!isfinite(n2) ||
   n2 < HEADING_ACCEL_NORM_SQ_MIN ||
   n2 > HEADING_ACCEL_NORM_SQ_MAX) {

    /* Calibration keeps the original restart behavior. */
    if(h->state != HEADING_READY) {
        h->accel_range_pending = 0;
        h->accel_range_since = 0;
        restart_cal(h, HC_ACCEL);
        h->tick = now;
        h->seen = 1;
        return;
    }

    if(!h->accel_range_pending) {
        h->accel_range_pending = 1;
        h->accel_range_since = now;
    }

    /* Continuous out-of-range observations covering 20 ms on either role. */
    if((uint32_t)(now - h->accel_range_since) >=
       HEADING_ACCEL_RANGE_HOLD_MS) {
        fail_sample(h, HEADING_RANGE, now,
            (uint16_t)(n2 < HEADING_ACCEL_NORM_SQ_MIN ?
                       HDB_RANGE_NORM_LOW : HDB_RANGE_NORM_HIGH));
        return;
    }

    /*
     * A zero vector cannot calculate tilt.
     * During its short qualification window, retain the tilt estimate
     * and continue yaw integration from the validated gyroscope.
     */
    if(n2 <= 0.0f) {
        h->raw_tilt_pending = 0;
        h->raw_tilt_since = 0;
        h->rate = -(s->gyro[2] - h->bias[2]);
        h->yaw = Heading_Wrap(
            h->yaw + h->rate * (float)dt * 0.001f);
        h->tick = now;
        h->seen = 1;
        return;
    }

    /* Nonzero samples continue through existing tilt protections. */
} else {
    h->accel_range_pending = 0;
    h->accel_range_since = 0;
}
    tilt=s->accel[2]/sqrtf(n2);
    if(tilt>1.0f)tilt=1.0f;if(tilt< -1.0f)tilt=-1.0f;
    h->tilt_deg=acosf(tilt)*57.2957795f;
    h->diagnostic_live.raw_tilt_deg=h->tilt_deg;h->diagnostic_live.flags|=HDF_RAW_TILT_VALID;
    if(h->tilt_deg>HEADING_TILT_LIMIT_DEG&&h->state!=HEADING_READY) {
        restart_cal(h,HC_TILT);
        h->tick=now;h->seen=1;return;
    }
#if FOLLOW_ROLE == FOLLOW_ROLE_CHASSIS
    /* Preserve an immediate large-angle stop. The short READY qualification
     * below applies only between the unchanged 15 and 45 degree limits. */
    if(h->state==HEADING_READY && h->tilt_deg>HEADING_CHASSIS_TILT_HARD_DEG) {
        fail_sample(h,HEADING_TILT,now,HDB_TILT_CHASSIS_HARD);
        h->tick=now;h->seen=1;return;
    }
#endif
    if(h->seen && dt>HEADING_MAX_GAP_MS) {
        if(h->state==HEADING_READY) {fail_sample(h,HEADING_TIMING,now,HDB_TIMING_SAMPLE_GAP);return;}
        restart_cal(h,HC_GAP);dt=0;
    }
    h->tick=now;h->seen=1;
    if(h->state==HEADING_CALIBRATING) {
        if((uint32_t)(now-h->start_tick)<HEADING_WARM_MS) return;
        if(fabsf(s->gyro[0])>3||fabsf(s->gyro[1])>3||fabsf(s->gyro[2])>3 ||
           n2<86.0f||n2>106.0f) {
            restart_cal(h,(n2<86.0f||n2>106.0f)?HC_ACCEL:HC_MOTION);return;
        }
        ++h->samples;h->cal_ms+=dt;
        for(i=0;i<3;i++) {
            float delta=s->gyro[i]-h->mean[i];
            h->mean[i]+=delta/(float)h->samples;
            h->m2[i]+=delta*(s->gyro[i]-h->mean[i]);
        }
        if(h->cal_ms>=HEADING_CAL_MS && h->samples>=1000U) {
            float variance[3];uint8_t mask=Heading_WindowVariance(h,variance);
            if(mask) {
                memcpy(h->rejected.variance,variance,sizeof(variance));
                h->rejected.samples=h->samples;h->rejected.ms=h->cal_ms;
                h->rejected.tick=now;h->rejected.axis_mask=mask;++h->variance_rejects;
                restart_cal(h,HC_VARIANCE);return;
            }
            for(i=0;i<3;i++)h->bias[i]=h->mean[i];
            h->cal_temperature=h->temperature;h->yaw=0;h->rate=0;h->state=HEADING_READY;
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
            seed_gravity(h,s,sqrtf(n2));
            if(!h->gravity_valid)fail_sample(h,HEADING_RANGE,now,HDB_EST_SEED);
#endif
        }
        return;
    }
    /* Do not silently adapt bias while the chassis is actually turning. */
    if(fabsf(h->temperature-h->cal_temperature)>8.0f) {fail_sample(h,HEADING_TEMPERATURE,now,HDB_TEMP_DRIFT);return;}
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
    if(!handheld_tilt(h,s,sqrtf(n2),dt,now)) {
        fail_sample(h,HEADING_RANGE,now,h->diagnostic_live.branch);return;
    }
    if(h->state==HEADING_ERROR)return;
#else
    /* Only consecutive valid, fresh READY observations qualify a chassis
     * candidate. Invalid/range/temperature inputs and an overdue sample have
     * already taken their original fault path; no overdue interval can turn
     * into a qualified tilt. A level observation immediately resets the run. */
    if(h->tilt_deg>HEADING_TILT_LIMIT_DEG) {
        if(!h->raw_tilt_pending) {h->raw_tilt_pending=1;h->raw_tilt_since=now;}
        if((uint32_t)(now-h->raw_tilt_since)>=HEADING_CHASSIS_TILT_HOLD_MS) {
            fail_sample(h,HEADING_TILT,now,HDB_TILT_CHASSIS_HOLD);return;
        }
    } else {h->raw_tilt_pending=0;h->raw_tilt_since=0;}
#endif
    h->rate=-(s->gyro[2]-h->bias[2]);
    h->yaw=Heading_Wrap(h->yaw+h->rate*(float)dt*0.001f);
}

void Heading_Update(Heading *h,const HeadingSample *s,uint32_t now) {
    HeadingDiagnostic *d=&h->diagnostic_live;
    memset(d,0,sizeof(*d));d->sample_tick=now;d->sample_number=h->total_samples+1U;
    d->dt_ms=h->seen?(uint32_t)(now-h->tick):0;d->flags=HDF_SAMPLE;
    d->source=1;if(!d->dt_ms)d->flags|=HDF_DT_ZERO;
    heading_update(h,s,now);
    diagnostic_capture(h,now);d->error=h->error;
}
static void diagnostic_put16(uint8_t *p,uint16_t x) {p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8);}
static void diagnostic_put32(uint8_t *p,uint32_t x) {
    unsigned i;for(i=0;i<4;i++)p[i]=(uint8_t)(x>>(8*i));
}
static void diagnostic_putfloat(uint8_t *p,float x) {
    uint32_t bits;memcpy(&bits,&x,4);diagnostic_put32(p,bits);
}
static void diagnostic_write(const HeadingDiagnostic *d,uint8_t *p) {
    unsigned i;
    diagnostic_put32(p,d->tick);diagnostic_put32(p+4,d->sample_tick);
    diagnostic_put32(p+8,d->sample_number);diagnostic_put32(p+12,d->dt_ms);
    diagnostic_put32(p+16,d->raw_pending_ms);diagnostic_put32(p+20,d->flags);
    diagnostic_put16(p+24,d->branch);p[26]=d->error;p[27]=d->source;p[28]=d->state;p[29]=d->axis;
    diagnostic_putfloat(p+32,d->accel_norm_sq);diagnostic_putfloat(p+36,d->raw_tilt_deg);
    diagnostic_putfloat(p+40,d->predicted_tilt_deg);diagnostic_putfloat(p+44,d->corrected_tilt_deg);
    diagnostic_putfloat(p+48,d->innovation_deg);
    for(i=0;i<3;i++) {diagnostic_putfloat(p+52+4*i,d->gravity[i]);diagnostic_putfloat(p+64+4*i,d->bias[i]);}
    diagnostic_putfloat(p+76,d->temperature);diagnostic_putfloat(p+80,d->cal_temperature);
    diagnostic_putfloat(p+84,d->yaw);diagnostic_putfloat(p+88,d->rate);
    diagnostic_put32(p+92,d->raw_tilt_since);diagnostic_put32(p+96,d->last_good_tick);
    diagnostic_put32(p+100,d->cal_ms);diagnostic_put32(p+104,d->total_samples);
}
void Heading_DiagnosticWrite(const Heading *h,uint8_t out[HEADING_DIAGNOSTIC_BYTES]) {
    memset(out,0,HEADING_DIAGNOSTIC_BYTES);memcpy(out,"HD42",4);
    out[4]=1;out[5]=FOLLOW_ROLE;out[6]=h->fault.valid;out[7]=HEADING_DIAGNOSTIC_RECORD_BYTES;
    diagnostic_put16(out+8,HEADING_DIAGNOSTIC_BYTES);diagnostic_put32(out+12,1U);
    diagnostic_write(&h->diagnostic_live,out+16);diagnostic_write(&h->diagnostic_first,out+128);
    diagnostic_putfloat(out+240,HEADING_ACCEL_NORM_SQ_MIN);diagnostic_putfloat(out+244,HEADING_ACCEL_NORM_SQ_MAX);
    diagnostic_putfloat(out+248,HEADING_GYRO_HARD_DPS);diagnostic_putfloat(out+252,8.0f);
}
