#include "manual_pid.h"
#include <string.h>
#include <math.h>

static float clamp(float x,float limit) { return x>limit?limit:(x< -limit?-limit:x); }
void MP_Init(MP_Control *c) {
    unsigned i; const int8_t signs[4]=MP_CW_SIGNS;
    const MP_Gain initial[4]=MP_INITIAL_GAINS;
    memset(c,0,sizeof(*c));
    c->mode=MP_MODE_KEYBOARD; /* SPEED sets magnitude; a KEY command starts motion. */
    c->last_motion=MP_MOTION_CW;
    c->filter_ms=MP_FILTER_DEFAULT_MS;
    c->follow_normal_scale=1;
    for(i=0;i<4;i++) { c->gain[i]=initial[i]; c->direction[i]=signs[i]; }
}
void MP_Stop(MP_Control *c,uint8_t fault) {
    c->speed=0; c->saturated=0; c->motion=MP_MOTION_STOP; c->leased=0;
    c->follow_armed=0;c->follow_brake=0;c->follow_target=0;
    c->follow_friction=0;c->follow_bias=0;
    c->follow_normal_scale=1;
    if(fault && !c->fault) c->fault=fault;
    memset(c->output,0,sizeof(c->output)); memset(c->pid,0,sizeof(c->pid));
}
void MP_FollowTarget(MP_Control *c,float raw_rpm,uint8_t members) {
    unsigned i;float magnitude;
    if(c->mode!=MP_MODE_FOLLOW||c->fault||!isfinite(raw_rpm)||!members||members>15U) {
        MP_Stop(c,12);return;
    }
    raw_rpm=clamp(raw_rpm,(float)c->setting);
    /* No integral/current is carried across a stop or reversal. */
    if(c->follow_brake||!raw_rpm || raw_rpm*c->follow_target<0 || c->follow_members!=members) {
        memset(c->pid,0,sizeof(c->pid));memset(c->output,0,sizeof(c->output));
        c->follow_bias=0;
    }
    c->follow_brake=0;c->follow_target=raw_rpm;c->follow_members=members;c->follow_armed=1;
    magnitude=fabsf(raw_rpm);
    c->speed=magnitude?(uint16_t)(magnitude<1?1:magnitude):0;
    for(i=0;i<4;i++)if(raw_rpm)c->direction[i]=(int8_t)(raw_rpm<0?-1:1);
    c->motion=raw_rpm?(raw_rpm*MP_YAW_CW_SIGN>0?MP_MOTION_CW:MP_MOTION_CCW):MP_MOTION_STOP;
}
void MP_FollowBrake(MP_Control *c,uint8_t members) {
    if(c->mode!=MP_MODE_FOLLOW||c->fault||!members||members>15U) {MP_Stop(c,12);return;}
    if(!c->follow_brake||c->follow_members!=members) {
        memset(c->pid,0,sizeof(c->pid));memset(c->output,0,sizeof(c->output));
    }
    c->follow_brake=1;c->follow_armed=1;c->follow_members=members;
    c->follow_target=0;c->speed=0;c->motion=MP_MOTION_STOP;
    c->follow_friction=c->follow_bias=0;c->follow_normal_scale=1;
}
/* Strict decimal, at most 3 decimals; bounded before multiplication. */
static int number(const char *s,int maximum,int *milli) {
    int n=0,f=0,p=100,has=0;
    while(*s>='0'&&*s<='9') {
        has=1; if(n>maximum/10) return 0;
        n=n*10+(*s++-'0'); if(n>maximum) return 0;
    }
    if(!has) return 0;
    if(*s=='.') {
        ++s; has=0;
        while(*s>='0'&&*s<='9'&&p) {has=1; f+=(*s++-'0')*p; p/=10;}
        if(!has) return 0;
    }
    if(*s || n*1000+f>maximum*1000) return 0;
    *milli=n*1000+f; return 1;
}
static int motion_id(const char *s) {
    static const char keys[]="WSADQE";
    const char *p;
    if(!s[0] || s[1]) return -1;
    if(s[0]>='0' && s[0]<='6') return s[0]-'0';
    p=strchr(keys,s[0]); return p?(int)(p-keys)+1:-1;
}
static void set_motion(MP_Control *c,uint8_t motion) {
    const int8_t ccw[4]=MP_CCW_SIGNS,back[4]=MP_BACKWARD_SIGNS,left[4]=MP_LEFT_SIGNS;
    unsigned i;
    if(c->motion!=motion) {
        memset(c->pid,0,sizeof(c->pid)); memset(c->output,0,sizeof(c->output));
    }
    for(i=0;i<4;i++) {
        if(motion==MP_MOTION_FORWARD) c->direction[i]=(int8_t)-back[i];
        else if(motion==MP_MOTION_BACKWARD) c->direction[i]=back[i];
        else if(motion==MP_MOTION_LEFT) c->direction[i]=left[i];
        else if(motion==MP_MOTION_RIGHT) c->direction[i]=(int8_t)-left[i];
        else c->direction[i]=(int8_t)(motion==MP_MOTION_CW?-ccw[i]:ccw[i]);
    }
    c->motion=motion; c->last_motion=motion;
}
int MP_Command(MP_Control *c,const char *s,uint32_t now) {
    int v; unsigned k=c->selected; float *gain=0;
    if(!strcmp(s,"STOP")) {MP_Stop(c,0); c->fault=0; return 1;}
    /* Follow owns yaw until an EXPLICIT mode command. Background keyboard
     * renewals cannot steal it. KEY=0 remains an immediate stop. */
    if(c->mode==MP_MODE_FOLLOW &&
       ((!strncmp(s,"KEY=",4)&&strcmp(s,"KEY=0"))||!strncmp(s,"MOVE=",5)||
        !strncmp(s,"SINGLE=",7)||!strncmp(s,"DIR=",4))) {++c->rejected;return 0;}
    /* KEY is renewed by the PC every 100 ms; loss of renewals stops at 500 ms.
     * MOVE is an explicit, latched bench command for direct VOFA operation. */
    if(!strncmp(s,"KEY=",4) || !strncmp(s,"MOVE=",5)) {
        uint8_t key=(uint8_t)(s[0]=='K');
        int motion=motion_id(s+(key?4:5));
        if(motion>=0) {
            if(!motion) {MP_Stop(c,0); return 1;}
            if(c->fault) {++c->rejected; return 0;}
            if(c->mode!=(key?MP_MODE_KEYBOARD:MP_MODE_ALL)) MP_Stop(c,0);
            c->mode=(uint8_t)(key?MP_MODE_KEYBOARD:MP_MODE_ALL);
            set_motion(c,(uint8_t)motion);c->leased=key;c->key_tick=now;
            c->speed=c->setting;return 1;
        }
    }
    /* SINGLE=n selects an existing ESC ID. It does not program its hardware ID.
     * A mode change always cancels the previous motion and clears all currents. */
    if(!strncmp(s,"SINGLE=",7) && number(s+7,4,&v) && v>=1000 && v%1000==0) {
        MP_Stop(c,0); c->fault=0; c->mode=MP_MODE_SINGLE;
        c->selected=(uint8_t)(v/1000-1); return 1;
    }
    if(!strcmp(s,"MODE=SINGLE") || !strcmp(s,"MODE=ALL") || !strcmp(s,"MODE=KEY")) {
        MP_Stop(c,0); c->fault=0;
        c->mode=(uint8_t)(!strcmp(s,"MODE=KEY")?MP_MODE_KEYBOARD:
                         (!strcmp(s,"MODE=ALL")?MP_MODE_ALL:MP_MODE_SINGLE));
        if(c->mode==MP_MODE_ALL) set_motion(c,MP_MOTION_CW); /* Preserve legacy all-positive raw output. */
        return 1;
    }
    if(!strncmp(s,"SPEED=",6) && number(s+6,MP_SPEED_MAX,&v) && v%1000==0) {
        if(!v) {c->setting=0;MP_Stop(c,0); c->fault=0; return 1;}
        if(c->fault) {
            ++c->rejected; return 0;
        }
        c->setting=(uint16_t)(v/1000);
        if((c->mode!=MP_MODE_KEYBOARD&&c->mode!=MP_MODE_FOLLOW) || c->leased) {
            if(c->mode==MP_MODE_ALL && !c->motion) c->motion=c->last_motion;
            c->speed=c->setting;
        }
        return 1;
    }
    if(!strncmp(s,"WHEEL=",6) && number(s+6,4,&v) && v>=1000 && v%1000==0) {
        uint8_t next=(uint8_t)(v/1000-1);
        if(c->mode==MP_MODE_SINGLE && next!=c->selected) MP_Stop(c,0);
        c->selected=next; return 1;
    }
    if(!strncmp(s,"DIR=",4) && c->speed==0 && (!strcmp(s+4,"1")||!strcmp(s+4,"-1"))) {
        c->direction[k]=(int8_t)(s[4]=='-'?-1:1); return 1;
    }
    if(c->speed==0 && (!strcmp(s,"EST=LPF")||!strcmp(s,"EST=KF"))) {
        uint8_t next=(uint8_t)(!strcmp(s,"EST=KF")?MP_EST_KALMAN:MP_EST_LPF);
        if(next!=c->estimator) {
            c->estimator=next;
            memset(c->pid,0,sizeof(c->pid));memset(c->output,0,sizeof(c->output));
            memset(&c->average,0,sizeof(c->average));
        }
        return 1;
    }
    /* Change feedback bandwidth only at standstill; 0 restores raw feedback. */
    if(!strncmp(s,"FILTER=",7) && c->speed==0 &&
       number(s+7,MP_FILTER_MAX_MS,&v) && v%1000==0) {
        c->filter_ms=(uint16_t)(v/1000);c->filter_ready=0;return 1;
    }
    if(!strncmp(s,"KP=",3)&&number(s+3,30,&v)) gain=&c->gain[k].kp;
    else if(!strncmp(s,"KI=",3)&&number(s+3,30,&v)) gain=&c->gain[k].ki;
    else if(!strncmp(s,"KD=",3)&&number(s+3,1,&v)) gain=&c->gain[k].kd;
    if(gain) {
        float value=(float)v*0.001f;
        if(*gain!=value) {*gain=value; memset(&c->pid[k],0,sizeof(c->pid[k]));}
        return 1;
    }
    ++c->rejected; return 0;
}
static float control_feedback(const MP_Control *c,unsigned i) {
    if(c->estimator==MP_EST_KALMAN)return MK_Rpm(&c->kalman[i]);
    return (c->filter_ready&(1U<<i))?c->filtered[i]:(float)c->feedback[i].rpm;
}
static void average_step(MP_Control *c,uint32_t elapsed_ms) {
    MP_Average *a=&c->average;
    unsigned i,j;
    for(i=0;i<MP_WHEELS;i++) {
        uint32_t remaining=elapsed_ms;
        if(!(c->fresh&(1U<<i)) || elapsed_ms>20U ||
           (c->estimator==MP_EST_KALMAN&&!c->kalman[i].ready)) {
            /* Do not retain old data across missing feedback or a timing gap. */
            a->partial_sum[i]=0; a->partial_ms[i]=0;
            a->value[i]=0; a->next[i]=0; a->count[i]=0;
            continue;
        }
        while(remaining) {
            uint32_t span=MP_AVERAGE_BUCKET_MS-a->partial_ms[i];
            if(span>remaining) span=remaining;
            a->partial_sum[i]+=control_feedback(c,i)*(float)span;
            a->partial_ms[i]=(uint16_t)(a->partial_ms[i]+span);
            remaining-=span;
            if(a->partial_ms[i]==MP_AVERAGE_BUCKET_MS) {
                float sum=0;
                a->history[i][a->next[i]]=a->partial_sum[i]/(float)MP_AVERAGE_BUCKET_MS;
                a->next[i]=(uint8_t)((a->next[i]+1U)%MP_AVERAGE_BUCKETS);
                if(a->count[i]<MP_AVERAGE_BUCKETS) ++a->count[i];
                /* Re-sum the small ring to avoid indefinite rounding drift. */
                for(j=0;j<a->count[i];j++) sum+=a->history[i][j];
                a->value[i]=sum/(float)a->count[i];
                a->partial_sum[i]=0; a->partial_ms[i]=0;
            }
        }
    }
}
void MP_Step(MP_Control *c,uint32_t now,uint32_t elapsed_ms,uint8_t key_down) {
    unsigned i; float dt=(float)elapsed_ms*0.001f;
    uint8_t members=(uint8_t)(c->mode==MP_MODE_FOLLOW?c->follow_members:
                             (c->mode==MP_MODE_SINGLE?(1U<<c->selected):15U));
    float current_limit=MP_CURRENT_LIMIT;
    c->fresh=0; c->saturated=0;
    for(i=0;i<4;i++) {
        uint8_t bit=(uint8_t)(1U<<i);
        if(c->feedback[i].seen && (uint32_t)(now-c->feedback[i].tick)<MP_FEEDBACK_MS) {
            float raw=(float)c->feedback[i].rpm;
            c->fresh|=bit;
            /* Track signed rotor RPM even when stopped. Reacquired feedback
             * starts at its measured value, never at a fabricated zero. */
            if(!(c->filter_ready&bit) || !c->filter_ms) c->filtered[i]=raw;
            else if(elapsed_ms) c->filtered[i]+=((float)elapsed_ms/
                ((float)c->filter_ms+(float)elapsed_ms))*(raw-c->filtered[i]);
            c->filter_ready|=bit;
            if(elapsed_ms<=20U) {
                MK_Update(&c->kalman[i],c->feedback[i].encoder,c->feedback[i].rpm,
                          c->feedback[i].tick,c->feedback[i].sequence,
                          c->feedback[i].cycles,c->sample_clock_hz);
            } else MK_Reset(&c->kalman[i]);
        } else {c->filter_ready&=(uint8_t)~bit;MK_Reset(&c->kalman[i]);}
    }
    average_step(c,elapsed_ms); /* Never used by the PID or protection logic. */
    if(key_down) MP_Stop(c,6);
    if(c->leased && (uint32_t)(now-c->key_tick)>=MP_KEY_LEASE_MS) MP_Stop(c,c->speed?10:0);
    if(c->speed||c->follow_armed) {
        if((c->fresh&members)!=members) MP_Stop(c,1);
        else if(elapsed_ms>20U) MP_Stop(c,3);
        for(i=0;i<4;i++) if((members&(1U<<i)) &&
            (c->feedback[i].rpm>6000||c->feedback[i].rpm< -6000)) MP_Stop(c,7);
        if(c->estimator==MP_EST_KALMAN)for(i=0;i<4;i++)
            if((members&(1U<<i))&&!c->kalman[i].ready)MP_Stop(c,11);
    }
    if(c->mode==MP_MODE_FOLLOW) {
        if(!isfinite(c->follow_friction)||c->follow_friction<0||
           c->follow_friction>MP_FRICTION_MAX_RAW||!isfinite(c->follow_bias)||
           fabsf(c->follow_bias)>MP_FRICTION_MAX_RAW||!isfinite(c->follow_normal_scale)||
           c->follow_normal_scale<0||c->follow_normal_scale>1)MP_Stop(c,12);
        if(c->follow_brake)c->follow_bias=0;
        else if(!c->speed)c->follow_bias=0;
        else if(elapsed_ms) {
            float scale=(MP_FRICTION_ZERO_RPM-fabsf(c->follow_target))/
                        (MP_FRICTION_ZERO_RPM-MP_FRICTION_FULL_RPM);
            float goal,span=MP_FRICTION_SLEW_RAW_MS*(float)elapsed_ms;
            if(scale<0)scale=0;if(scale>1)scale=1;
            goal=c->follow_friction*scale*c->follow_normal_scale*(c->follow_target<0?-1.0f:1.0f);
            c->follow_bias+=clamp(goal-c->follow_bias,span);
        }
    } else c->follow_bias=0;
    if((!c->speed&&!c->follow_brake) || !elapsed_ms) return;
    for(i=0;i<4;i++) {
        MP_PID *p=&c->pid[i]; const MP_Gain *g=&c->gain[i];
        float actual=control_feedback(c,i);
        float target=c->mode==MP_MODE_FOLLOW?c->follow_target:
                     (float)c->speed*(float)c->direction[i];
        float error=target-actual, integral, out;
        if(!(members&(1U<<i))) {c->output[i]=0; continue;}
        if(!p->ready) {p->last=actual; p->ready=1;}
        p->derivative+=(dt/(0.01f+dt))*((actual-p->last)/dt-p->derivative);
        p->last=actual;
        if(c->mode==MP_MODE_FOLLOW&&c->follow_brake) {
            float raw=(float)c->feedback[i].rpm;
            float goal=clamp(-g->kp*actual-g->kd*p->derivative,MP_FOLLOW_BRAKE_LIMIT_RAW);
            float next=(float)c->output[i]+clamp(goal-(float)c->output[i],
                             MP_FOLLOW_BRAKE_SLEW_RAW_MS*(float)elapsed_ms);
            p->integral=0;
            /* Check AFTER slew: a wheel crossing zero must never turn an old
             * brake current into a driving current, even with LPF latency. */
            if(fabsf(raw)<=MP_FOLLOW_BRAKE_ZERO_RPM||next*raw>=0)next=0;
            c->output[i]=(int16_t)clamp(next,fminf(current_limit,MP_FOLLOW_BRAKE_LIMIT_RAW));
            continue;
        }
        integral=clamp(p->integral+g->ki*error*dt,current_limit);
        out=g->kp*error+integral-g->kd*p->derivative;
        if(c->mode==MP_MODE_FOLLOW)out=out*c->follow_normal_scale+c->follow_bias;
        /* Freeze, rather than wind up, while the normal stop tail is fading.
         * With scale=1 this is exactly the original anti-windup decision. */
        if((c->mode!=MP_MODE_FOLLOW||c->follow_normal_scale==1)&&
           ((out<=current_limit&&out>=-current_limit)||(out>current_limit&&error<0)||(out< -current_limit&&error>0))) p->integral=integral;
        out=g->kp*error+p->integral-g->kd*p->derivative;
        if(c->mode==MP_MODE_FOLLOW)out=out*c->follow_normal_scale+c->follow_bias;
        if(out>=current_limit||out<=-current_limit) c->saturated|=(uint8_t)(1U<<i);
        c->output[i]=(int16_t)clamp(out,current_limit);
    }
}
void MP_Telemetry(const MP_Control *c,float d[MP_TELEMETRY_CHANNELS]) {
    unsigned i,k=c->selected;
    d[0]=c->mode==MP_MODE_FOLLOW?fabsf(c->follow_target):(float)c->speed;
    d[1]=(float)c->feedback[k].rpm*c->direction[k];
    d[2]=(float)c->output[k]; d[3]=c->gain[k].kp; d[4]=c->gain[k].ki; d[5]=c->gain[k].kd;
    d[6]=(float)(k+1); d[7]=c->speed?1.0f:0.0f; d[8]=(float)c->fault; d[9]=(float)c->fresh;
    d[10]=(float)c->saturated; d[11]=(float)c->direction[k];
    for(i=0;i<4;i++) d[12+i]=(float)c->feedback[i].rpm*c->direction[i];
    d[16]=(float)FOLLOW_VERSION;
    d[17]=(float)c->mode; /* 0: single; 1: latched ALL; 2: leased keyboard. */
    d[18]=(float)c->motion; /* 0 stop, 1 W, 2 S, 3 A, 4 D, 5 Q, 6 E. */
    d[19]=(float)c->setting; /* Saved speed magnitude, retained on KEY=0/STOP. */
    d[20]=control_feedback(c,k)*c->direction[k];
    d[21]=(float)c->filter_ms;
    /* Warm-up uses only acquired data, never zero-padded history. After 5 s,
     * value covers the latest 40 complete buckets; up to 124 ms behind now. */
    d[22]=(c->average.count[k]?c->average.value[k]:
            (c->average.partial_ms[k]?c->average.partial_sum[k]/
             (float)c->average.partial_ms[k]:0.0f))*c->direction[k];
    d[23]=MK_Rpm(&c->kalman[k])*c->direction[k];
    d[24]=(float)c->estimator; /* 0 old LPF/bypass, 1 angle+speed Kalman. */
}
