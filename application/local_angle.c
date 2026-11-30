#include "local_angle.h"
#include <math.h>
#include <string.h>

static int healthy(const Heading *h,uint32_t now) {
    return Heading_Healthy(h,now)&&isfinite(h->yaw)&&isfinite(h->rate);
}
static int observe(LocalAngle *l,AngleFollow *f,const Heading *h,uint32_t now) {
    float delta,next;
    if(!l->zero_valid)return 0;
    if(!healthy(h,now)) {l->zero_valid=0;AF_Stop(f,AF_IMU);return 0;}
    if((uint32_t)(h->tick-l->sample_tick)>LOCAL_TRACK_MAX_MS||
       !isfinite(l->last_yaw)||!isfinite(l->accumulated)) {
        l->zero_valid=0;AF_Stop(f,LA_TRACK_LOST);return 0;
    }
    /* Only adjacent wrapped observations are unwrapped. Never wrap the
     * accumulated angle or target error: +1800 must mean five CW turns. */
    delta=Heading_Wrap(h->yaw-l->last_yaw);next=l->accumulated+delta;
    if(!isfinite(delta)||fabsf(delta)>=180.0f||!isfinite(next)) {
        l->zero_valid=0;AF_Stop(f,LA_TRACK_LOST);return 0;
    }
    l->last_yaw=h->yaw;l->sample_tick=h->tick;l->accumulated=next;
    f->actual=next;f->error=f->target-next;
    if(fabsf(next)>LOCAL_MAX_DEG) {l->zero_valid=0;AF_Stop(f,LA_LIMIT);return 0;}
    return 1;
}
static uint8_t expired(const LocalAngle *l,uint32_t now) {
    if(!l->keep_seen||(uint32_t)(now-l->keep_tick)>=LOCAL_LEASE_MS)return LA_LEASE_EXPIRED;
    if((uint32_t)(now-l->start_tick)>=LOCAL_RUN_MS)return LA_RUN_TIMEOUT;
    return 0;
}
void LA_Reset(LocalAngle *l) {memset(l,0,sizeof(*l));}
int LA_Zero(LocalAngle *l,AngleFollow *f,const Heading *h,uint32_t now) {
    if(!l->enabled||f->role!=FOLLOW_ROLE_CHASSIS||f->state!=AF_IDLE||
       !healthy(h,now)||fabsf(h->rate)>3.0f)return 0;
    f->zero=h->yaw;f->target=f->actual=f->error=f->rpm=0;f->settled=0;
    AF_ResetMotion(f);
    l->last_yaw=h->yaw;l->sample_tick=h->tick;l->accumulated=0;
    l->zero_valid=1;return 1;
}
int LA_Target(LocalAngle *l,AngleFollow *f,float target) {
    if(!l->enabled||!l->zero_valid||f->state!=AF_IDLE||
       !isfinite(target)||fabsf(target)>LOCAL_MAX_DEG||!isfinite(f->actual)||
       fabsf(target-f->actual)>LOCAL_MAX_DEG)return 0;
    f->target=target;f->error=target-f->actual;f->settled=0;
    return 1;
}
int LA_Keep(LocalAngle *l,AngleFollow *f,uint32_t now) {
    uint8_t fault;
    if(!l->enabled)return 0;
    /* RX is serviced before control. A late KEEP must not hide an expired
     * lease or extend the hard run deadline between two control steps. */
    if(f->state==AF_ACTIVE&&(fault=expired(l,now))!=0) {
        AF_Stop(f,fault);l->keep_seen=0;return 0;
    }
    l->keep_seen=1;l->keep_tick=now;return 1;
}
int LA_Start(LocalAngle *l,AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed) {
    float actual,error;
    if(!l->enabled||!l->zero_valid||f->role!=FOLLOW_ROLE_CHASSIS||f->state!=AF_IDLE||
       !healthy(h,now)||fabsf(h->rate)>3.0f||!LA_LeaseRemaining(l,now)||
       !speed||speed>LOCAL_MAX_RPM||!isfinite(f->zero)||!isfinite(f->target)||
       fabsf(f->target)>LOCAL_MAX_DEG)return 0;
    if(!observe(l,f,h,now))return 0;
    actual=l->accumulated;error=f->target-actual;
    /* Both the absolute target and this run's travel are limited to5 turns. */
    if(fabsf(error)>LOCAL_MAX_DEG)return 0;
    f->actual=actual;f->error=error;f->rpm=0;f->settled=0;
    AF_ResetMotion(f);
    f->state=AF_ACTIVE;f->fault=0;f->command_phase=AF_CMD_STOP;
    l->start_tick=now;return 1;
}
void LA_Step(LocalAngle *l,AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed) {
    uint8_t fault;
    f->rpm=0;
    if(!l->enabled)return;
    /* STOP/update retains the origin and keeps counting, never silently
     * forgetting revolutions between two manually requested runs. */
    if(l->zero_valid&&!observe(l,f,h,now))return;
    if(f->state!=AF_ACTIVE)return;
    if(!l->zero_valid||!healthy(h,now)) {AF_Stop(f,AF_IMU);return;}
    fault=expired(l,now);
    if(fault) {AF_Stop(f,fault);l->keep_seen=0;return;}
    if(!speed||speed>LOCAL_MAX_RPM||!isfinite(f->target)||
       fabsf(f->target)>LOCAL_MAX_DEG) {AF_Stop(f,LA_LIMIT);return;}
    AF_ControlAt(f,h,now,speed);
}
uint32_t LA_LeaseRemaining(const LocalAngle *l,uint32_t now) {
    uint32_t elapsed=(uint32_t)(now-l->keep_tick);
    return l->keep_seen&&elapsed<LOCAL_LEASE_MS?LOCAL_LEASE_MS-elapsed:0;
}
uint32_t LA_RunRemaining(const LocalAngle *l,const AngleFollow *f,uint32_t now) {
    uint32_t elapsed=(uint32_t)(now-l->start_tick);
    return l->enabled&&f->state==AF_ACTIVE&&elapsed<LOCAL_RUN_MS?LOCAL_RUN_MS-elapsed:0;
}
