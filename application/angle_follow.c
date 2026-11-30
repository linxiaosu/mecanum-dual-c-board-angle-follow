#include "angle_follow.h"
#include <math.h>
#include <string.h>
static uint32_t get32(const uint8_t *d) {
    return (uint32_t)d[0]|((uint32_t)d[1]<<8)|((uint32_t)d[2]<<16)|((uint32_t)d[3]<<24);
}
static void put32(uint8_t *d,uint32_t x) {
    unsigned i;for(i=0;i<4;i++)d[i]=(uint8_t)(x>>(8*i));
}
static uint8_t crc8(const uint8_t *d) {
    unsigned i,j;uint8_t c=0;
    for(i=0;i<7;i++){c^=d[i];for(j=0;j<8;j++)c=(uint8_t)((c&128)?(c<<1)^0x07:c<<1);}
    return c;
}
static void track_target_received(AngleFollow *f,float target,uint32_t received) {
    uint32_t dt;float rate,alpha;
    if(!f->track_source_seen) {
        f->track_source_seen=1;f->track_source_angle=target;
        f->track_source_tick=received;f->track_rate_tick=received;
        f->track_target_rate=0;f->track_rate_valid=0;return;
    }
    dt=(uint32_t)(received-f->track_source_tick);
    if(dt<5U)return; /* Coalesced timestamps never divide by zero or age a rate. */
    rate=(target-f->track_source_angle)*1000.0f/(float)dt;
    f->track_source_angle=target;f->track_source_tick=received;
    f->track_rate_tick=received;
    if(dt>FOLLOW_TRACK_RATE_FRESH_MS||!isfinite(rate)||fabsf(rate)>700.0f) {
        f->track_target_rate=0;f->track_rate_valid=0;return;
    }
    /* A held target must remove feedforward promptly, not keep a filter tail.
     * Reset across a sign change so old motion cannot delay the new intent. */
    if(fabsf(rate)<=FOLLOW_TRACK_SOURCE_MOVING_DPS)f->track_target_rate=0;
    else {
        if(!f->track_rate_valid||rate*f->track_target_rate<0)f->track_target_rate=0;
        alpha=(float)dt/(FOLLOW_TRACK_RATE_TAU_MS+(float)dt);
        f->track_target_rate+=alpha*(rate-f->track_target_rate);
    }
    f->track_rate_valid=1;
}
uint32_t AF_PeerAge(const AngleFollow *f,uint32_t now) {
    return f->peer_seen?(uint32_t)(now-f->peer_tick):65535U;
}
int AF_Busy(const AngleFollow *f) {
    return f->state==AF_STOP_SYNC||f->state==AF_ALIGN||
           f->state==AF_WAIT_RUN||f->state==AF_ACTIVE;
}
uint32_t AF_RunRemaining(const AngleFollow *f,uint32_t now) {
    uint32_t age=(uint32_t)(now-f->run_tick);
    return f->state==AF_ACTIVE&&age<FOLLOW_RUN_MS?FOLLOW_RUN_MS-age:0;
}
void AF_Init(AngleFollow *f,uint8_t role,uint32_t seed) {
    memset(f,0,sizeof(*f));f->role=role;f->seed=seed;
    f->kp=5.0f;f->kd=0;f->tolerance=2.0f;f->exit_tolerance=4.0f;
    f->smooth_parameters.accel=FOLLOW_SMOOTH_ACCEL;
    f->smooth_parameters.decel=FOLLOW_SMOOTH_DECEL;
    f->smooth_parameters.jerk=FOLLOW_SMOOTH_JERK;
    f->smooth_parameters.response=FOLLOW_SMOOTH_RESPONSE;
    f->smooth_parameters.lookahead_s=FOLLOW_SMOOTH_LOOKAHEAD_S;
    f->smooth_parameters.finish_s=FOLLOW_SMOOTH_FINISH_S;
    AF_ResetMotion(f);
    /* Defaults are a starting point for MANUAL bench tuning, not verified gains. */
}
void AF_Stop(AngleFollow *f,uint8_t fault) {
    f->state=fault?AF_FAULT:AF_IDLE;f->fault=fault;f->rpm=0;f->settled=0;
    f->command_phase=AF_CMD_STOP;f->command_seen=0;f->zero_valid=0;f->tracking_valid=0;
    AF_ResetMotion(f);f->normal_output_scale=0;
}
static void capture_zero(AngleFollow *f,const Heading *h) {
    f->zero=h->yaw;f->zero_valid=1;f->actual=0;
    f->tracked_yaw=h->yaw;f->tracked_tick=h->tick;f->tracking_valid=1;
}
float AF_Relative(const AngleFollow *f,const Heading *h) {
    float delta;
    if(!f->zero_valid||!f->tracking_valid||!isfinite(f->zero)||
       (uint32_t)(h->tick-f->tracked_tick)>HEADING_MAX_GAP_MS||
       !isfinite(f->actual)||!isfinite(f->tracked_yaw)||!isfinite(h->yaw))return NAN;
    delta=Heading_Wrap(h->yaw-f->tracked_yaw);
    if(!isfinite(delta)||fabsf(delta)>=180.0f)return NAN;
    return f->actual+delta;
}
int AF_Start(AngleFollow *f,const Heading *h,uint32_t now) {
    if(f->role!=FOLLOW_ROLE_CHASSIS||AF_Busy(f)||!f->seed||!Heading_Healthy(h,now)||
       !isfinite(h->yaw)||!isfinite(h->rate)||
       fabsf(h->rate)>3||AF_PeerAge(f,now)>=FOLLOW_TIMEOUT_MS||!(f->peer_flags&1))return 0;
    f->seed=f->seed*1664525U+1013904223U;
    if(!f->seed)f->seed=1;
    f->session=f->seed;capture_zero(f,h);
    f->start_tick=now;f->state=AF_STOP_SYNC;
    f->fault=0;f->settled=0;f->target=f->actual=f->error=f->rpm=0;
    AF_ResetMotion(f);
    f->command_phase=AF_CMD_STOP;return 1;
}
void AF_Receive(AngleFollow *f,const Heading *h,const uint8_t d[8],uint32_t now) {
    AF_ReceiveAt(f,h,d,now,now);
}
void AF_ReceiveAt(AngleFollow *f,const Heading *h,const uint8_t d[8],uint32_t received,uint32_t now) {
    uint32_t token=get32(d+2),elapsed;uint8_t seq,flags=0,phase=0;
    int16_t angle=0;
    if(f->role==FOLLOW_ROLE_HANDHELD) {
        phase=d[1];seq=d[6];
        if(d[0]!=0xc1||phase>AF_CMD_RUN||d[7]!=crc8(d)) {++f->rejected;return;}
    } else {
        angle=(int16_t)((uint16_t)d[6]|((uint16_t)d[7]<<8));seq=d[1];flags=(uint8_t)(d[0]&7);
        if((d[0]&0xf0)!=0xa0||(d[0]&8)||angle< -18000||angle>18000||
           ((flags&4)&&!(flags&2))||((flags&2)&&!(flags&1))) {++f->rejected;return;}
    }
    if((uint32_t)(now-received)>FOLLOW_RX_MAX_AGE_MS) {
        ++f->stale;
        /* Delayed stop/withdrawal may stop the current session, but never
         * refresh freshness or authorize a new handshake. */
        if(token==f->session&&AF_Busy(f)&&
           ((f->role==FOLLOW_ROLE_HANDHELD&&phase==AF_CMD_STOP)||
            (f->role==FOLLOW_ROLE_CHASSIS&&f->state==AF_ACTIVE&&flags!=7)))AF_Stop(f,AF_STOPPED);
        return;
    }
    /* Receive is serviced before control: a late heartbeat must not hide an
     * already expired lease/deadline between two control steps. */
    if(AF_Busy(f)) {
        if(!Heading_Healthy(h,now)) {AF_Stop(f,AF_IMU);return;}
        if(AF_PeerAge(f,now)>=FOLLOW_TIMEOUT_MS) {AF_Stop(f,AF_LINK);return;}
        if(f->state==AF_ACTIVE&&!AF_RunRemaining(f,now)) {AF_Stop(f,AF_RUN_TIMEOUT);return;}
        if(f->state!=AF_ACTIVE&&(uint32_t)(now-f->start_tick)>=FOLLOW_ALIGN_MS) {
            AF_Stop(f,AF_ALIGN_TIMEOUT);return;
        }
    }
    if(f->peer_seen&&token==f->peer_session&&
       ((uint8_t)(seq-f->peer_seq)==0||(uint8_t)(seq-f->peer_seq)>=128U)) {
        ++f->duplicates;return;
    }
    if(f->role==FOLLOW_ROLE_CHASSIS&&AF_Busy(f)&&token!=f->session) {
        ++f->session_rejected;
        if(f->state!=AF_STOP_SYNC)AF_Stop(f,AF_SESSION);
        return;
    }
    elapsed=f->peer_seen?(uint32_t)(received-f->peer_tick):0;
    if(f->role==FOLLOW_ROLE_CHASSIS&&f->state==AF_ACTIVE&&flags==7) {
        float target=(float)angle*0.01f;
        if(fabsf(target)>FOLLOW_MAX_DEG) {AF_Stop(f,AF_LIMIT);return;}
        if(fabsf(target-f->target)>
           FOLLOW_MAX_RATE*((float)elapsed+2.0f)*0.001f+2.0f) {
            AF_Stop(f,AF_JUMP);return;
        }
    }
    f->peer_seen=1;f->peer_seq=seq;f->peer_tick=received;f->peer_session=token;
    if(f->role==FOLLOW_ROLE_HANDHELD) {
        if(phase==AF_CMD_STOP) {
            uint8_t prepared=(uint8_t)(token&&
                (token!=f->session||(f->state==AF_IDLE&&f->command_seen)));
            AF_Stop(f,0);f->session=token;f->command_seen=prepared;return;
        }
        if(token!=f->session||!f->command_seen) {
            ++f->session_rejected;AF_Stop(f,AF_SESSION);return;
        }
        if(phase==AF_CMD_ALIGN) {
            if(f->state==AF_IDLE) {
                if(!Heading_Healthy(h,now)||!isfinite(h->yaw)||fabsf(h->rate)>3) {
                    AF_Stop(f,AF_IMU);return;
                }
                capture_zero(f,h);f->state=AF_ALIGN;f->fault=0;
                f->command_phase=AF_CMD_ALIGN;f->start_tick=now;
            } else if(f->state!=AF_ALIGN)AF_Stop(f,AF_SESSION);
            return;
        }
        if(phase==AF_CMD_RUN&&(f->state==AF_ALIGN||f->state==AF_ACTIVE)) {
            if(f->state==AF_ALIGN) {
                if(fabsf(h->rate)>3||fabsf(AF_Relative(f,h))>2) {
                    AF_Stop(f,AF_MOVED);return;
                }
                f->run_tick=now;
            }
            f->state=AF_ACTIVE;f->command_phase=AF_CMD_RUN;return;
        }
        AF_Stop(f,AF_SESSION);
    } else {
        f->peer_flags=flags;
        if(f->state==AF_IDLE||f->state==AF_FAULT)return;
        if(!(flags&1)) {AF_Stop(f,AF_IMU);return;}
        if(fabsf(AF_Relative(f,h))>2&&f->state!=AF_ACTIVE) {
            AF_Stop(f,AF_MOVED);return;
        }
        if(f->state==AF_STOP_SYNC) {
            if(flags!=1) {AF_Stop(f,AF_SESSION);return;}
            f->state=AF_ALIGN;f->command_phase=AF_CMD_ALIGN;return;
        }
        if(!(flags&2)) {
            if(f->state!=AF_ALIGN)AF_Stop(f,AF_SESSION);
            return;
        }
        if(fabsf((float)angle*0.01f)>FOLLOW_MAX_DEG) {AF_Stop(f,AF_LIMIT);return;}
        f->target=(float)angle*0.01f;
        if(f->state==AF_ALIGN) {
            if(flags!=3||fabsf(h->rate)>3||fabsf(f->target)>2) {AF_Stop(f,AF_MOVED);return;}
            f->state=AF_WAIT_RUN;f->command_phase=AF_CMD_RUN;
        } else if(f->state==AF_WAIT_RUN&&(flags&4)) {
            f->state=AF_ACTIVE;f->run_tick=now;
        } else if(f->state==AF_ACTIVE&&!(flags&4))AF_Stop(f,AF_SESSION);
        if(f->state==AF_ACTIVE&&flags==7&&f->smooth_enabled&&f->stage!=AF_SINGLE)
            track_target_received(f,f->target,received);
    }
}
void AF_Step(AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed) {
    f->rpm=0;
    if(!AF_Busy(f))return;
    if(!Heading_Healthy(h,now)) {AF_Stop(f,AF_IMU);return;}
    if(AF_PeerAge(f,now)>=FOLLOW_TIMEOUT_MS) {AF_Stop(f,AF_LINK);return;}
    if(f->state!=AF_ACTIVE && (uint32_t)(now-f->start_tick)>=FOLLOW_ALIGN_MS) {
        AF_Stop(f,AF_ALIGN_TIMEOUT);return;
    }
    {
        float relative=AF_Relative(f,h);
        if(!isfinite(relative)) {AF_Stop(f,AF_IMU);return;}
        f->actual=relative;f->tracked_yaw=h->yaw;f->tracked_tick=h->tick;
    }
    if(f->role==FOLLOW_ROLE_HANDHELD&&fabsf(f->actual)>FOLLOW_MAX_DEG) {
        AF_Stop(f,AF_LIMIT);return;
    }
    if(f->state!=AF_ACTIVE&&(fabsf(f->actual)>2||fabsf(h->rate)>3)) {
        AF_Stop(f,AF_MOVED);return;
    }
    if(f->state==AF_ACTIVE&&!AF_RunRemaining(f,now)) {AF_Stop(f,AF_RUN_TIMEOUT);return;}
    if(f->role==FOLLOW_ROLE_HANDHELD)return;
    if(f->state!=AF_ACTIVE)return;
    if(!speed||speed>FOLLOW_MAX_RPM||!isfinite(f->target)||fabsf(f->target)>FOLLOW_MAX_DEG) {
        AF_Stop(f,AF_LIMIT);return;
    }
    /* Signed positions share the captured origin. Do not reverse direction
     * at the half-turn boundary (e.g. +180 target with -0.01 actual). */
    f->error=f->target-f->actual;
    if(f->smooth_enabled&&f->stage!=AF_SINGLE)AF_TrackControlAt(f,h,now,speed);
    else AF_ControlAt(f,h,now,speed);
}
void AF_Control(AngleFollow *f,const Heading *h,uint16_t speed) {
    f->rpm=0;
    if(!isfinite(f->error)||!isfinite(f->kp)||!isfinite(f->kd)) {AF_Stop(f,AF_IMU);return;}
    if(fabsf(f->error)<=f->tolerance && fabsf(h->rate)<3.0f)f->settled=1;
    if(fabsf(f->error)>f->exit_tolerance||fabsf(h->rate)>=3.0f)f->settled=0;
    if(f->settled||!speed)return;
    f->rpm=f->kp*f->error-f->kd*h->rate;
    if(f->rpm>(float)speed)f->rpm=(float)speed;
    if(f->rpm< -(float)speed)f->rpm=-(float)speed;
}
static float smooth_clip(float x,float limit) {
    return x>limit?limit:(x< -limit?-limit:x);
}
int AF_SmoothParametersValid(const AF_SmoothParameters *p) {
    return isfinite(p->accel)&&p->accel>=50&&p->accel<=2400&&
           isfinite(p->decel)&&p->decel>=50&&p->decel<=2000&&
           isfinite(p->jerk)&&p->jerk>=500&&p->jerk<=90000&&
           isfinite(p->response)&&p->response>=2&&p->response<=36&&
           isfinite(p->lookahead_s)&&p->lookahead_s>=0&&p->lookahead_s<=.600001f&&
           isfinite(p->finish_s)&&p->finish_s>=.049999f&&p->finish_s<=1.000001f&&
           p->jerk+.01f>=p->response*fmaxf(p->accel,p->decel);
}
void AF_ResetMotion(AngleFollow *f) {
    f->raw_rpm=f->smooth_rpm=f->smooth_accel=0;
    f->smooth_seen=f->smooth_finishing=f->smooth_reversing=0;
    f->smooth_reverse_ramp=0;
    f->smooth_direction=0;f->smooth_tick=f->smooth_dt_ms=0;
    f->normal_output_scale=1;
    f->smooth_phase=f->smooth_enabled?AF_SMOOTH_IDLE:AF_SMOOTH_OFF;
    f->track_control_active=f->track_brake=f->track_feedback_valid=0;
    f->track_source_seen=f->track_rate_valid=f->track_near_seen=f->track_quiet_seen=0;
    f->track_intent_dir=f->track_brake_origin=0;
    f->track_source_tick=f->track_rate_tick=f->track_quiet_tick=f->track_near_tick=0;
    f->track_source_angle=f->track_target_rate=f->track_feedforward_rpm=0;
    f->track_feedback_mean=f->track_feedback_max=0;
}
void AF_TrackObserveFeedback(AngleFollow *f,float mean_rpm,float max_abs_rpm,uint8_t valid) {
    f->track_feedback_valid=(uint8_t)(valid&&isfinite(mean_rpm)&&isfinite(max_abs_rpm)&&
                                     max_abs_rpm>=0&&fabsf(mean_rpm)<=max_abs_rpm+.01f);
    f->track_feedback_mean=f->track_feedback_valid?mean_rpm:0;
    f->track_feedback_max=f->track_feedback_valid?max_abs_rpm:0;
}
void AF_TrackControlAt(AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed) {
    AngleFollow base;float desired,position,ff,dt,approach,planning_error,limit,wanted,step;
    uint32_t elapsed;uint8_t moving,finishing,reverse_intent,opposite;
    int8_t motion_sign=0;
    if(!f->smooth_enabled||f->stage==AF_SINGLE) {AF_ControlAt(f,h,now,speed);return;}
    if(!isfinite(h->rate)||!isfinite(f->error)||!isfinite(f->kp)||!isfinite(f->kd)||
       !isfinite(f->smooth_rpm)||!isfinite(f->smooth_accel)||
       !isfinite(f->normal_output_scale)||f->normal_output_scale<0||f->normal_output_scale>1||
       !AF_SmoothParametersValid(&f->smooth_parameters)||!speed||speed>FOLLOW_MAX_RPM) {
        AF_Stop(f,AF_IMU);return;
    }
    if(f->stage==AF_ALL&&!f->track_feedback_valid) {AF_Stop(f,AF_MOTOR);return;}
    if(!f->track_rate_valid||(uint32_t)(now-f->track_rate_tick)>FOLLOW_TRACK_RATE_FRESH_MS||
       !isfinite(f->track_target_rate)) {
        f->track_target_rate=0;f->track_rate_valid=0;
        if((uint32_t)(now-f->track_rate_tick)>FOLLOW_TRACK_RATE_FRESH_MS)f->track_source_seen=0;
    }
    moving=(uint8_t)(f->track_rate_valid&&fabsf(f->track_target_rate)>FOLLOW_TRACK_SOURCE_MOVING_DPS);
    if(moving)f->track_quiet_seen=0;
    else {
        if(!f->track_quiet_seen){f->track_quiet_seen=1;f->track_quiet_tick=now;}
        if((uint32_t)(now-f->track_quiet_tick)>=FOLLOW_TRACK_QUIET_MS)f->track_intent_dir=0;
    }
    base=*f;base.settled=(uint8_t)(!moving&&(f->settled||f->smooth_finishing));
    AF_Control(&base,h,speed);
    if(base.state==AF_FAULT){AF_Stop(f,base.fault);return;}
    finishing=(uint8_t)(!moving&&base.settled);
    position=f->kp*f->error-f->kd*h->rate;
    /* Lookahead shapes only the position correction, never cancels feedforward. */
    approach=h->rate*(f->error<0?-1.0f:1.0f);
    if(approach>0&&position*f->error>0&&f->kp>0) {
        planning_error=fmaxf(f->tolerance,fabsf(f->error)-approach*f->smooth_parameters.lookahead_s);
        position=copysignf(fminf(fabsf(position),f->kp*planning_error),position);
    }
    ff=moving?smooth_clip(f->track_target_rate*FOLLOW_TRACK_RPM_PER_DPS*FOLLOW_TRACK_FF_GAIN,
                         (float)speed*FOLLOW_TRACK_FF_CAP_SHARE):0;
    f->track_feedforward_rpm=ff;
    desired=finishing?0:smooth_clip(position+ff,(float)speed);
    if(fabsf(h->rate)>=3)motion_sign=(int8_t)(h->rate<0?-1:1);
    else if(f->stage==AF_ALL&&f->track_feedback_valid&&fabsf(f->track_feedback_mean)>=FOLLOW_TRACK_NEAR_RPM)
        motion_sign=(int8_t)(f->track_feedback_mean<0?-1:1);
    reverse_intent=(uint8_t)(moving&&fabsf(f->track_target_rate)>FOLLOW_TRACK_REVERSE_DPS&&
                            motion_sign&&f->track_target_rate*(float)motion_sign<0);
    if(reverse_intent)f->track_intent_dir=(int8_t)(f->track_target_rate<0?-1:1);
    /* During a continuing reversal, opposing position correction may slow the
     * new motion but cannot re-accelerate the old direction. This latch clears
     * when the source holds or deliberately changes its intent again. */
    if(moving&&f->track_intent_dir) {
        int8_t direction=(int8_t)(f->track_target_rate<0?-1:1);
        if(direction!=f->track_intent_dir&&fabsf(f->track_target_rate)>FOLLOW_TRACK_REVERSE_DPS)
            f->track_intent_dir=direction;
        if(direction==f->track_intent_dir&&!finishing)
            desired=(float)direction*fmaxf(desired*(float)direction,
                                           fabsf(ff)*FOLLOW_TRACK_INTENT_MIN_SHARE);
    }
    desired=smooth_clip(desired,(float)speed);f->raw_rpm=desired;
    f->smooth_finishing=finishing;f->settled=0;f->smooth_reverse_ramp=0;
    if(!f->track_control_active) {
        f->track_control_active=1;f->smooth_seen=1;f->smooth_tick=now;
        f->smooth_rpm=f->rpm=f->track_feedback_valid?smooth_clip(f->track_feedback_mean,(float)speed):0;
        f->smooth_accel=0;f->normal_output_scale=finishing?0:1;
        f->smooth_phase=finishing?AF_SMOOTH_SETTLED:AF_SMOOTH_IDLE;
        f->settled=finishing;return;
    }
    elapsed=(uint32_t)(now-f->smooth_tick);if(!elapsed){f->rpm=f->smooth_rpm;return;}
    if(elapsed>20U){AF_Stop(f,AF_MOTOR);return;}
    f->smooth_tick=now;f->smooth_dt_ms=elapsed;dt=(float)elapsed*.001f;
    opposite=(uint8_t)((motion_sign&&desired*(float)motion_sign<0)||
        (f->stage==AF_ALL&&f->track_feedback_valid&&f->track_feedback_max>=FOLLOW_TRACK_NEAR_RPM&&
         desired*f->smooth_rpm<0));
    if(f->track_brake&&moving&&fabsf(f->track_target_rate)>FOLLOW_TRACK_REVERSE_DPS&&
       f->track_target_rate*(float)f->track_brake_origin>0&&
       desired*(float)f->track_brake_origin>0) {
        f->track_brake=0;f->track_near_seen=0;
        f->smooth_rpm=f->track_feedback_valid?smooth_clip(f->track_feedback_mean,(float)speed):0;
        f->smooth_accel=0;
    }
    if(!f->track_brake&&(reverse_intent||opposite)) {
        f->track_brake=1;f->track_brake_origin=motion_sign?motion_sign:(int8_t)(f->smooth_rpm<0?-1:1);
        f->track_near_seen=0;f->smooth_rpm=f->smooth_accel=f->rpm=0;
    }
    if(f->track_brake) {
        uint8_t near=(uint8_t)(fabsf(h->rate)<3&&
            (f->stage==AF_DRY||(f->track_feedback_valid&&f->track_feedback_max<FOLLOW_TRACK_NEAR_RPM)));
        f->normal_output_scale=1;f->smooth_reversing=1;f->smooth_phase=AF_SMOOTH_REVERSE;
        f->smooth_rpm=f->smooth_accel=f->rpm=0;
        if(!near)f->track_near_seen=0;
        else if(!f->track_near_seen){f->track_near_seen=1;f->track_near_tick=now;}
        else if((uint32_t)(now-f->track_near_tick)>=FOLLOW_TRACK_NEAR_MS) {
            f->track_brake=0;f->track_near_seen=0;
        }
        if(f->track_brake)return;
    }
    f->smooth_reversing=0;
    if(!motion_sign&&desired*f->smooth_rpm<0&&fabsf(h->rate)<3&&
       (f->stage==AF_DRY||(f->track_feedback_valid&&f->track_feedback_max<FOLLOW_TRACK_NEAR_RPM)))
        f->smooth_rpm=f->smooth_accel=0; /* No old virtual-speed wait after a physical stop. */
    if(finishing)f->normal_output_scale=fmaxf(0,f->normal_output_scale-dt/f->smooth_parameters.finish_s);
    else f->normal_output_scale=1; /* Accel/jerk already bound the speed demand. */
    limit=(desired*f->smooth_rpm<0||fabsf(desired)<fabsf(f->smooth_rpm))?
          f->smooth_parameters.decel:f->smooth_parameters.accel;
    wanted=smooth_clip((desired-f->smooth_rpm)*f->smooth_parameters.response,limit);
    step=f->smooth_parameters.jerk*dt;
    f->smooth_accel+=smooth_clip(wanted-f->smooth_accel,step);
    {
        float previous=f->smooth_rpm;
        f->smooth_rpm+=f->smooth_accel*dt;
        /* A normal zero-demand tail must land on exact zero rather than
         * overshooting under its residual jerk-limited acceleration. */
        if(finishing&&(previous==0||previous*f->smooth_rpm<=0))
            f->smooth_rpm=f->smooth_accel=0;
    }
    if(fabsf(f->smooth_rpm)>(float)speed){f->smooth_rpm=smooth_clip(f->smooth_rpm,(float)speed);f->smooth_accel=0;}
    if(fabsf(f->smooth_rpm-desired)<.01f&&fabsf(f->smooth_accel)<.1f){f->smooth_rpm=desired;f->smooth_accel=0;}
    f->rpm=f->smooth_rpm;f->smooth_direction=f->rpm==0?0:(int8_t)(f->rpm<0?-1:1);
    if(finishing) {
        f->smooth_phase=AF_SMOOTH_FINISH;
        if(f->rpm==0&&f->normal_output_scale==0){f->settled=1;f->smooth_phase=AF_SMOOTH_SETTLED;}
    } else if(fabsf(desired-f->rpm)<.1f)f->smooth_phase=AF_SMOOTH_TRACK;
    else if(f->smooth_accel*f->rpm<0)f->smooth_phase=AF_SMOOTH_DECEL;
    else f->smooth_phase=AF_SMOOTH_ACCEL;
}
void AF_ControlAt(AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed) {
    AngleFollow base;
    float desired,dt,limit,wanted_accel,step,approach,planning_error,output_ramp_s;
    uint32_t elapsed;
    uint8_t finishing,reversing,braking,was_settled=f->settled;
    f->track_control_active=0;
    if(!f->smooth_enabled) {
        AF_Control(f,h,speed);
        f->raw_rpm=f->rpm;f->smooth_rpm=f->rpm;f->smooth_accel=0;
        f->normal_output_scale=1;f->smooth_phase=AF_SMOOTH_OFF;
        f->smooth_seen=0;f->smooth_reverse_ramp=0;return;
    }
    /* The original loop computes an unmodified demand and hysteresis latch.
     * Settled is published only after the normal-motion tail is fully zero. */
    base=*f;base.settled=(uint8_t)(f->settled||f->smooth_finishing);
    AF_Control(&base,h,speed);
    if(base.state==AF_FAULT) {AF_Stop(f,base.fault);return;}
    if(!isfinite(h->rate)||!isfinite(f->smooth_rpm)||!isfinite(f->smooth_accel)||
       !isfinite(f->normal_output_scale)||f->normal_output_scale<0||
       f->normal_output_scale>1||!AF_SmoothParametersValid(&f->smooth_parameters)) {AF_Stop(f,AF_IMU);return;}
    f->raw_rpm=base.rpm;finishing=base.settled;
    f->smooth_finishing=finishing;f->settled=0;
    if(!f->smooth_seen) {
        f->smooth_seen=1;f->smooth_tick=now;f->smooth_dt_ms=0;
        f->smooth_rpm=f->smooth_accel=f->rpm=0;
        f->normal_output_scale=base.rpm==0?0:1;
        f->smooth_phase=finishing?AF_SMOOTH_SETTLED:AF_SMOOTH_IDLE;
        f->settled=finishing;return;
    }
    elapsed=(uint32_t)(now-f->smooth_tick);f->smooth_dt_ms=elapsed;
    if(!elapsed) {f->rpm=f->smooth_rpm;f->settled=was_settled;return;}
    /* Never catch up a long control gap by issuing a large motion step. */
    if(elapsed>20U) {AF_Stop(f,AF_MOTOR);return;}
    f->smooth_tick=now;dt=(float)elapsed*0.001f;desired=base.rpm;
    reversing=(uint8_t)(f->smooth_direction&&desired*(float)f->smooth_direction<0);
    f->smooth_reversing=reversing;
    if(reversing)f->smooth_reverse_ramp=1;
    else if(finishing||desired==0)f->smooth_reverse_ramp=0;
    if(reversing&&f->normal_output_scale==0&&fabsf(h->rate)<3) {
        /* Once the old output has faded and measured rotation is low, the
         * remaining virtual RPM/acceleration no longer describes motion.
         * Retire it now instead of waiting seconds for a slow decel profile.
         * Keep one exact zero demand so old PID/bias is cleared before the
         * next tick starts the opposite direction with the bounded reverse
         * recovery ramp, independently of the normal arrival finish time. */
        f->smooth_rpm=f->smooth_accel=f->rpm=0;f->smooth_direction=0;
        f->smooth_reversing=0;f->smooth_phase=AF_SMOOTH_REVERSE;return;
    }
    braking=(uint8_t)(finishing||reversing||desired==0);
    if(finishing||reversing)desired=0;
    else if(desired*f->error>0&&f->kp>0) {
        /* Degrees minus deg/s * seconds: no wheel-RPM/degree substitution.
         * Preserve a nonzero approach demand outside the entry tolerance. */
        approach=h->rate*(f->error<0?-1.0f:1.0f);
        if(approach>0) {
            planning_error=fmaxf(f->tolerance,fabsf(f->error)-
                                approach*f->smooth_parameters.lookahead_s);
            desired=copysignf(fminf(fabsf(desired),f->kp*planning_error),desired);
        }
    }
    output_ramp_s=f->smooth_reverse_ramp?FOLLOW_SMOOTH_REVERSE_S:f->smooth_parameters.finish_s;
    if(braking) {
        f->normal_output_scale=fmaxf(0,f->normal_output_scale-dt/output_ramp_s);
    } else {
        f->normal_output_scale=fminf(1,f->normal_output_scale+dt/output_ramp_s);
        if(f->normal_output_scale==1)f->smooth_reverse_ramp=0;
    }
    limit=(desired*f->smooth_rpm<0||fabsf(desired)<fabsf(f->smooth_rpm))?
          f->smooth_parameters.decel:f->smooth_parameters.accel;
    wanted_accel=smooth_clip((desired-f->smooth_rpm)*f->smooth_parameters.response,limit);
    step=f->smooth_parameters.jerk*dt;
    f->smooth_accel+=smooth_clip(wanted_accel-f->smooth_accel,step);
    f->smooth_rpm+=f->smooth_accel*dt;
    /* A speed cap is a hard constraint, including a manually lowered cap. */
    if(fabsf(f->smooth_rpm)>(float)speed) {
        f->smooth_rpm=smooth_clip(f->smooth_rpm,(float)speed);f->smooth_accel=0;
    }
    /* Normal reversing reaches an exact zero before accepting the new sign. */
    if(braking&&f->smooth_direction&&
       f->smooth_rpm*(float)f->smooth_direction<0) {
        f->smooth_rpm=f->smooth_accel=0;
    }
    if(fabsf(f->smooth_rpm-desired)<0.01f&&fabsf(f->smooth_accel)<0.1f) {
        f->smooth_rpm=desired;f->smooth_accel=0;
    }
    if(fabsf(f->smooth_rpm)>0.01f)
        f->smooth_direction=(int8_t)(f->smooth_rpm<0?-1:1);
    f->rpm=f->smooth_rpm;
    if(finishing) {
        f->smooth_phase=AF_SMOOTH_FINISH;
        if(f->rpm==0&&f->normal_output_scale==0) {
            f->settled=1;f->smooth_phase=AF_SMOOTH_SETTLED;
        }
    } else if(reversing)f->smooth_phase=AF_SMOOTH_REVERSE;
    else if(braking)f->smooth_phase=AF_SMOOTH_FINISH;
    else if(fabsf(desired-f->rpm)<0.1f)f->smooth_phase=AF_SMOOTH_TRACK;
    else if(f->smooth_accel*f->rpm<0)f->smooth_phase=AF_SMOOTH_DECEL;
    else f->smooth_phase=AF_SMOOTH_ACCEL;
}
void AF_Packet(AngleFollow *f,const Heading *h,uint32_t now,uint8_t d[8]) {
    memset(d,0,8);
    if(f->role==FOLLOW_ROLE_CHASSIS) {
        d[0]=0xc1;d[1]=f->command_phase;put32(d+2,f->session);d[6]=++f->tx_seq;d[7]=crc8(d);
    } else {
        uint8_t flags=(uint8_t)(Heading_Healthy(h,now)?1:0);
        int16_t angle=0;
        if(flags&&f->zero_valid&&(f->state==AF_ALIGN||f->state==AF_ACTIVE)) {
            float relative=AF_Relative(f,h);
            if(!isfinite(relative)||fabsf(relative)>FOLLOW_MAX_DEG)flags=0;
            else {
                flags|=2;if(f->state==AF_ACTIVE)flags|=4;
                angle=(int16_t)(relative*100.0f);
            }
        }
        d[0]=(uint8_t)(0xa0|flags);d[1]=++f->tx_seq;put32(d+2,f->session);
        d[6]=(uint8_t)angle;d[7]=(uint8_t)((uint16_t)angle>>8);
    }
}
