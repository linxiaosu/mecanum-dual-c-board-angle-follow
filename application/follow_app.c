#include "follow_app.h"
#include <string.h>
#include <math.h>
static int busy(const AngleFollow *f) {return AF_Busy(f);}
static int decimal(const char *s,unsigned max,float *out) {
    unsigned n=0,f=0,p=100,has=0;
    while(*s>='0'&&*s<='9') {has=1;if(n>max)return 0;n=n*10U+(unsigned)(*s++-'0');}
    if(!has||n>max)return 0;
    if(*s=='.') {
        ++s;has=0;while(*s>='0'&&*s<='9'&&p){has=1;f+=(unsigned)(*s++-'0')*p;p/=10;}
        if(!has)return 0;
    }
    if(*s||n*1000U+f>max*1000U)return 0;
    *out=(float)n+(float)f*0.001f;return 1;
}
#if FOLLOW_ROLE == FOLLOW_ROLE_CHASSIS
static int smooth_parameters(const char *s,AF_SmoothParameters *p) {
    float v[6];unsigned i;
    for(i=0;i<6;i++) {
        char token[20];unsigned n=0;
        while(*s&&*s!=',') {if(n>=sizeof(token)-1)return 0;token[n++]=*s++;}
        token[n]=0;if(!decimal(token,90000,&v[i]))return 0;
        if(i<5) {if(*s++!=',')return 0;} else if(*s)return 0;
    }
    if(v[4]>600||v[5]<50||v[5]>1000)return 0;
    p->accel=v[0];p->decel=v[1];p->jerk=v[2];p->response=v[3];
    p->lookahead_s=v[4]*.001f;p->finish_s=v[5]*.001f;
    return AF_SmoothParametersValid(p);
}
#endif
void FA_Init(FollowApp *a,MP_Control *c,uint32_t seed,uint32_t now) {
    memset(a,0,sizeof(*a));Heading_Init(&a->heading,now);
    AF_Init(&a->follow,FOLLOW_ROLE,seed);
    a->diagnostic.boot=seed;
    IT_Init(&a->trace,seed,FOLLOW_ROLE);FA_PacketDiagnosticReset(a);
    if(FOLLOW_ROLE==FOLLOW_ROLE_HANDHELD) {c->mode=MP_MODE_FOLLOW;a->view=1;}
}
void FA_Stop(FollowApp *a,MP_Control *c,uint8_t reason) {
    if(a->follow.state==AF_ACTIVE)a->packet_run_session=a->follow.session;
    a->dump_mode=0;AF_Stop(&a->follow,reason);MP_Stop(c,0);
    a->local.keep_seen=0;
}
int FA_LinkEnabled(const FollowApp *a) {return !a->local.enabled;}
void FA_LinkReceive(FollowApp *a,MP_Control *c,const uint8_t data[8],uint32_t received,uint32_t now) {
    AngleFollow before;uint8_t *r=a->rx_context;uint32_t verdict=0;
    if(!FA_LinkEnabled(a))return;
    before=a->follow;
    if(before.state==AF_ACTIVE)a->packet_run_session=before.session;
    AF_ReceiveAt(&a->follow,&a->heading,data,received,now);
    if(a->follow.state==AF_ACTIVE)a->packet_run_session=a->follow.session;
    if(!a->rx_context_locked) {
        const AngleFollow *f=&a->follow;
        if(f->rejected!=before.rejected)verdict|=1U;if(f->stale!=before.stale)verdict|=2U;
        if(f->duplicates!=before.duplicates)verdict|=4U;if(f->session_rejected!=before.session_rejected)verdict|=8U;
        if(f->state!=before.state)verdict|=16U;if(f->fault!=before.fault)verdict|=32U;
        if(f->peer_tick!=before.peer_tick||(!before.peer_seen&&f->peer_seen))verdict|=64U;
        memset(r,0,64);memcpy(r,"AR42",4);r[4]=1;r[5]=f->role;r[6]=before.state;r[7]=f->state;
        IT_Put32(r+8,now);IT_Put32(r+12,received);memcpy(r+16,data,8);
        r[24]=before.fault;r[25]=before.command_phase;r[26]=before.peer_flags;r[27]=before.peer_seq;
        r[28]=f->fault;r[29]=f->command_phase;r[30]=f->peer_flags;r[31]=f->peer_seq;
        IT_Put32(r+32,before.peer_tick);IT_Put32(r+36,f->peer_tick);
        IT_Put32(r+40,before.session);IT_Put32(r+44,f->session);IT_Put32(r+48,verdict);
        IT_Put32(r+52,before.peer_session);IT_Put32(r+56,f->peer_session);IT_Put32(r+60,1U);
        if(f->state==AF_FAULT&&(before.state!=AF_FAULT||before.fault!=f->fault))a->rx_context_locked=1;
    }
    if(c->mode==MP_MODE_FOLLOW&&a->follow.state==AF_FAULT)MP_Stop(c,0);
}
void FA_LinkFault(FollowApp *a,MP_Control *c) {
    if(!FA_LinkEnabled(a))return;
    if(a->follow.state!=AF_FAULT||a->follow.fault!=AF_BUS) {
        if(c->mode==MP_MODE_FOLLOW)FA_Stop(a,c,AF_BUS);
        else AF_Stop(&a->follow,AF_BUS);
    }
}
int FA_Command(FollowApp *a,MP_Control *c,const char *s,uint32_t now) {
    AngleFollow *f=&a->follow;float v;float *dest=0;
    if(!strcmp(s,"STOP")||!strncmp(s,"VIEW=",5))a->dump_mode=0;
    if(!strcmp(s,"DUMP=LOCAL")||!strcmp(s,"DUMP=REMOTE")) {
        if(busy(f)||c->speed||c->follow_armed||a->local.enabled||a->recalibrate)goto reject;
        if(!strcmp(s,"DUMP=REMOTE")&&f->role!=FOLLOW_ROLE_CHASSIS)goto reject;
        a->dump_mode=(uint8_t)(!strcmp(s,"DUMP=LOCAL")?1:2);a->dump_offset=0;
        a->dump_wait_seen=0;a->dump_identity=a->dump_generation=a->dump_boot=0;return 1;
    }
    if(!strcmp(s,"VIEW=TRACESTATUS")) {
        if(busy(f)||c->speed||c->follow_armed||a->recalibrate)goto reject;
        a->view=16;return 1;
    }
    if(!strcmp(s,"VIEW=TRACEINFO")) {
        if(busy(f)||c->speed||c->follow_armed||a->recalibrate)goto reject;
        a->view=15;return 1;
    }
    if(!strcmp(s,"VIEW=TRACE")||!strcmp(s,"VIEW=REMOTETRACE")) {
        if(busy(f)||c->speed||c->follow_armed||a->recalibrate)goto reject;
        if(!strcmp(s,"VIEW=REMOTETRACE")&&f->role!=FOLLOW_ROLE_CHASSIS)goto reject;
        a->view=(uint8_t)(!strcmp(s,"VIEW=TRACE")?13:14);a->trace_cursor=0;return 1;
    }
    if(!strcmp(s,"VIEW=MOTOR")) {a->view=0;return 1;}
    if(!strcmp(s,"VIEW=SMOOTH")) {
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
        goto reject;
#else
        a->view=17;return 1;
#endif
    }
    if(!strcmp(s,"VIEW=SMOOTHSETUP")) {
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
        goto reject;
#else
        a->view=18;return 1;
#endif
    }
    if(!strcmp(s,"VIEW=TRACK")) {
        if(f->role!=FOLLOW_ROLE_CHASSIS)goto reject;
        a->view=19;return 1;
    }
    if(!strcmp(s,"VIEW=ANGLE")) {a->view=a->local.enabled?7:1;return 1;}
    if(!strcmp(s,"VIEW=LOCAL")) {if(!a->local.enabled)goto reject;a->view=7;return 1;}
    if(!strcmp(s,"VIEW=LOCALSETUP")) {if(!a->local.enabled)goto reject;a->view=8;return 1;}
    if(!strcmp(s,"VIEW=CAN")) {a->view=9;return 1;}
    if(!strcmp(s,"VIEW=FOLLOWSETUP")) {
        if(a->local.enabled||c->mode!=MP_MODE_FOLLOW)goto reject;
        a->view=10;return 1;
    }
    if(!strcmp(s,"CAN=RESET")) {
        if(busy(f)||c->speed||c->follow_armed||a->recalibrate)goto reject;
        FA_Stop(a,c,0);f->peer_seen=f->peer_flags=0;
        a->reset_link=1;return 1;
    }
    if(!strcmp(s,"VIEW=SETUP")) {a->view=2;return 1;}
    if(!strcmp(s,"VIEW=IMU")) {a->view=3;return 1;}
    if(!strcmp(s,"VIEW=VAR")) {a->view=4;return 1;}
    if(!strcmp(s,"VIEW=REJECT")) {a->view=5;return 1;}
    if(!strcmp(s,"VIEW=FAULT")) {a->view=6;return 1;}
    if(!strcmp(s,"VIEW=REMOTE")||!strcmp(s,"VIEW=REMOTEFAULT")) {
        if(f->role!=FOLLOW_ROLE_CHASSIS)goto reject;
        a->view=(uint8_t)(!strcmp(s,"VIEW=REMOTE")?11:12);return 1;
    }
    if(FOLLOW_ROLE==FOLLOW_ROLE_CHASSIS&&!strncmp(s,"SPEED=",6)) {
        if(c->mode==MP_MODE_FOLLOW&&
           !decimal(s+6,a->local.enabled?LOCAL_MAX_RPM:FOLLOW_MAX_RPM,&v))goto reject;
        if(!MP_Command(c,s,now))return -1;
        if(!c->setting)FA_Stop(a,c,0);
        return 1;
    }
    if(!strcmp(s,"STOP")||!strcmp(s,"KEY=0")||!strcmp(s,"SPEED=0")||!strcmp(s,"FOLLOW=OFF")) {
        FA_Stop(a,c,0);
        if(!strcmp(s,"FOLLOW=OFF"))return 1;
        return 0;
    }
    if(!strcmp(s,"MODE=FOLLOW")) {
        FA_Stop(a,c,0);
        if(a->local.enabled) {f->peer_seen=f->peer_flags=f->command_seen=0;f->actual=f->error=f->target=0;}
        LA_Reset(&a->local);a->remote_friction_raw=0;
        f->stage=AF_DRY;c->fault=0;c->mode=MP_MODE_FOLLOW;a->view=1;return 1;
    }
    if(!strcmp(s,"MODE=LOCAL")) {
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
        goto reject;
#else
        FA_Stop(a,c,0);LA_Reset(&a->local);a->local.enabled=1;
        f->peer_seen=f->peer_flags=f->command_seen=0;
        f->stage=AF_DRY;f->zero=f->target=f->actual=f->error=0;
        c->fault=0;c->mode=MP_MODE_FOLLOW;a->view=7;return 1;
#endif
    }
    if(!strcmp(s,"LOCAL=OFF")) {
        if(!a->local.enabled)goto reject;
        FA_Stop(a,c,0);return 1;
    }
    if(!strcmp(s,"LOCAL=KEEP")) {
        if(!LA_Keep(&a->local,f,now)) {if(a->local.enabled)MP_Stop(c,0);goto reject;}
        return 1;
    }
    if(!strcmp(s,"LOCAL=ZERO")) {
        if(c->fault||c->speed||c->follow_armed||a->recalibrate||
           !LA_Zero(&a->local,f,&a->heading,now))goto reject;
        return 1;
    }
    if(!strncmp(s,"ANGLE=",6)) {
        const char *value=s+6;int negative=0;
        if(*value=='-'||*value=='+') {negative=(*value=='-');++value;}
        if(c->fault||c->speed||c->follow_armed||a->recalibrate||
           !decimal(value,(unsigned)LOCAL_MAX_DEG,&v)||
           !LA_Target(&a->local,f,negative?-v:v))goto reject;
        return 1;
    }
    if(!strcmp(s,"LOCAL=ON")) {
        if(FOLLOW_ROLE!=FOLLOW_ROLE_CHASSIS||c->mode!=MP_MODE_FOLLOW||c->fault||
           c->speed||c->follow_armed||a->recalibrate||
           !LA_Start(&a->local,f,&a->heading,now,c->setting))goto reject;
        MP_Stop(c,0);return 1;
    }
    if(!strcmp(s,"IMU=CAL")) {
        if(c->speed||c->follow_armed||busy(f))goto reject;
        FA_Stop(a,c,0);a->local.zero_valid=0;
        if(a->local.enabled)f->zero=f->target=f->actual=f->error=0;
        c->mode=MP_MODE_FOLLOW;a->recalibrate=1;a->view=a->local.enabled?7:1;return 1;
    }
    if(!strcmp(s,"FOLLOW=ON")) {
        if(a->local.enabled||FOLLOW_ROLE!=FOLLOW_ROLE_CHASSIS||c->mode!=MP_MODE_FOLLOW||c->fault||
           a->recalibrate||a->reset_link||busy(f)||!c->setting||c->setting>FOLLOW_MAX_RPM||
           !AF_Start(f,&a->heading,now))goto reject;
        MP_Stop(c,0);return 1;
    }
    if(!strncmp(s,"STAGE=",6)) {
        if(FOLLOW_ROLE!=FOLLOW_ROLE_CHASSIS||busy(f)||c->speed||c->follow_armed)goto reject;
        if(!strcmp(s+6,"DRY"))f->stage=AF_DRY;
        else if(!strcmp(s+6,"SINGLE"))f->stage=AF_SINGLE;
        else if(!strcmp(s+6,"ALL"))f->stage=AF_ALL;
        else goto reject;
        FA_Stop(a,c,0);c->mode=MP_MODE_FOLLOW;return 1;
    }
    if(!strncmp(s,"SMCFG=",6)) {
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
        goto reject;
#else
        AF_SmoothParameters p;
        if(c->mode!=MP_MODE_FOLLOW||busy(f)||c->speed||c->follow_armed||
           a->recalibrate||a->reset_link||!smooth_parameters(s+6,&p))goto reject;
        f->smooth_parameters=p;AF_ResetMotion(f);return 1;
#endif
    }
    if(!strncmp(s,"SMOOTH=",7)) {
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
        goto reject;
#else
        if(c->mode!=MP_MODE_FOLLOW||busy(f)||
           c->speed||c->follow_armed||a->recalibrate||a->reset_link)goto reject;
        if(strcmp(s+7,"0")&&strcmp(s+7,"1"))goto reject;
        f->smooth_enabled=(uint8_t)(s[7]=='1');AF_ResetMotion(f);return 1;
#endif
    }
    if(!strncmp(s,"FRIC=",5)) {
        if(FOLLOW_ROLE!=FOLLOW_ROLE_CHASSIS||c->mode!=MP_MODE_FOLLOW||busy(f)||
           c->speed||c->follow_armed||!decimal(s+5,(unsigned)MP_FRICTION_MAX_RAW,&v))goto reject;
        if(a->local.enabled)a->local.friction_raw=v;
        else a->remote_friction_raw=v;
        return 1;
    }
    if(!strncmp(s,"AP=",3)&&decimal(s+3,30,&v))dest=&f->kp;
    else if(!strncmp(s,"AD=",3)&&decimal(s+3,30,&v))dest=&f->kd;
    else if(!strncmp(s,"ATOL=",5)&&decimal(s+5,10,&v))dest=&f->tolerance;
    else if(!strncmp(s,"AEXIT=",6)&&decimal(s+6,20,&v))dest=&f->exit_tolerance;
    if(dest) {
        if(FOLLOW_ROLE!=FOLLOW_ROLE_CHASSIS||busy(f)||c->speed||c->follow_armed)goto reject;
        if((dest==&f->tolerance&&(v<0.1f||v>=f->exit_tolerance))||
           (dest==&f->exit_tolerance&&v<=f->tolerance))goto reject;
        *dest=v;return 1;
    }
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
    goto reject; /* No legacy motor commands exist in the handheld build. */
#else
    if(!strncmp(s,"MODE=",5)) {
        if(strcmp(s,"MODE=KEY")&&strcmp(s,"MODE=ALL")&&strcmp(s,"MODE=SINGLE"))goto reject;
        FA_Stop(a,c,0);LA_Reset(&a->local);a->view=0;return 0;
    }
    if(c->mode==MP_MODE_FOLLOW) {
        if(!strncmp(s,"KEY=",4)||!strncmp(s,"MOVE=",5)||!strncmp(s,"SINGLE=",7)||
           !strncmp(s,"DIR=",4))goto reject;
        /* Bench membership cannot change while a single-wheel run is armed. */
        if(!strncmp(s,"WHEEL=",6)&&busy(f)&&f->stage==AF_SINGLE)goto reject;
        if((!strncmp(s,"EST=",4)||!strncmp(s,"FILTER=",7))&&busy(f))goto reject;
    }
    return 0;
#endif
reject:
    ++c->rejected;return -1;
}
void FA_Step(FollowApp *a,MP_Control *c,uint32_t now,uint8_t key_down) {
    AngleFollow *f=&a->follow;
    if(f->state==AF_ACTIVE)a->packet_run_session=f->session;
    if(key_down) {FA_Stop(a,c,AF_STOPPED);return;}
    if(c->mode!=MP_MODE_FOLLOW) {if(busy(f))AF_Stop(f,0);return;}
    if(c->fault&&busy(f))AF_Stop(f,AF_MOTOR);
    if(FOLLOW_ROLE==FOLLOW_ROLE_CHASSIS&&!a->local.enabled&&f->smooth_enabled&&f->stage!=AF_SINGLE) {
        float mean=0,maximum=0;uint8_t valid=1;unsigned i;
        for(i=0;i<4;i++) {
            float raw=(float)c->feedback[i].rpm;
            if(!c->feedback[i].seen||(uint32_t)(now-c->feedback[i].tick)>=MP_FEEDBACK_MS)valid=0;
            mean+=raw*(float)MP_YAW_CW_SIGN*.25f;
            if(fabsf(raw)>maximum)maximum=fabsf(raw);
        }
        AF_TrackObserveFeedback(f,mean,maximum,valid);
    }
    if(a->local.enabled)LA_Step(&a->local,f,&a->heading,now,c->setting);
    else AF_Step(f,&a->heading,now,c->setting);
    if(FOLLOW_ROLE==FOLLOW_ROLE_CHASSIS&&f->state==AF_ACTIVE&&f->stage!=AF_DRY) {
        uint8_t members=f->stage==AF_SINGLE?(uint8_t)(1U<<c->selected):15U;
        /* CW-positive yaw maps to the physically verified CW raw motor sign. */
        if(!a->local.enabled&&f->track_control_active&&f->track_brake)MP_FollowBrake(c,members);
        else MP_FollowTarget(c,MP_YAW_CW_SIGN*f->rpm,members);
        if(c->follow_armed) {
            c->follow_friction=c->follow_brake?0:(a->local.enabled?a->local.friction_raw:a->remote_friction_raw);
            c->follow_normal_scale=f->smooth_enabled?f->normal_output_scale:1;
        }
    } else MP_Stop(c,0);
}
static void diag_put32(uint8_t *p,uint32_t v) {
    unsigned i;for(i=0;i<4;i++)p[i]=(uint8_t)(v>>(8U*i));
}
static uint32_t diag_get32(const uint8_t *p) {
    return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static void diag_putfloat(uint8_t *p,float v) {
    uint32_t bits;memcpy(&bits,&v,4);diag_put32(p,bits);
}
static float diag_getfloat(const uint8_t *p) {
    uint32_t bits=diag_get32(p);float v;memcpy(&v,&bits,4);return v;
}
static uint32_t diag_crc(const uint8_t *p,unsigned count) {
    uint32_t crc=0xffffffffU;unsigned i;
    while(count--) {
        crc^=*p++;
        for(i=0;i<8;i++)crc=(crc>>1)^((crc&1U)?0xedb88320U:0U);
    }
    return ~crc;
}
int FA_DiagnosticPacket(FollowApp *a,uint32_t now,uint8_t data[8]) {
    FollowDiagnostic *r=&a->diagnostic;
    const Heading *h=&a->heading;const HeadingFaultSnapshot *s=&h->fault;unsigned i;
    typedef char float_must_be_32_bits[(sizeof(float)==4)?1:-1];
    (void)sizeof(float_must_be_32_bits);
    if(a->follow.role!=FOLLOW_ROLE_HANDHELD)return 0;
    if(!r->tx_ready||(uint32_t)(now-r->tx_tick)>FOLLOW_DIAG_ASSEMBLY_MS) {
        /* Capture once per block, including a latched first-fault snapshot.
         * Later live samples/calibration must not mix fragments from two events. */
        if(a->diag_pending_kind==1)a->diag_pending=0;
        memset(r->tx,0,sizeof(r->tx));
        r->tx[0]=(uint8_t)FOLLOW_VERSION;r->tx[1]=(uint8_t)(FOLLOW_VERSION>>8);
        r->tx[2]=h->state;r->tx[3]=h->error;r->tx[4]=(uint8_t)Heading_Healthy(h,now);
        r->tx[5]=s->valid;r->tx[6]=s->error;r->tx[7]=s->source;
        diag_put32(r->tx+8,r->boot);diag_put32(r->tx+12,now);diag_put32(r->tx+16,s->tick);
        for(i=0;i<3;i++) {
            diag_putfloat(r->tx+20+4*i,s->raw.gyro[i]);
            diag_putfloat(r->tx+32+4*i,s->raw.accel[i]);
        }
        diag_putfloat(r->tx+44,s->raw.temperature);diag_putfloat(r->tx+48,s->accel_norm);
        diag_putfloat(r->tx+52,s->tilt_deg);diag_put32(r->tx+56,diag_crc(r->tx,56));
        ++r->tx_seq;r->tx_part=0;r->tx_ready=1;r->tx_tick=now;
    }
    data[0]=(uint8_t)(0xd0U|r->tx_part);data[1]=r->tx_seq;
    memcpy(data+2,r->tx+6U*r->tx_part,6);return 1;
}
void FA_DiagnosticSent(FollowApp *a) {
    FollowDiagnostic *r=&a->diagnostic;
    if(a->follow.role!=FOLLOW_ROLE_HANDHELD||!r->tx_ready)return;
    if(++r->tx_part>=FOLLOW_DIAG_PARTS) {r->tx_part=0;r->tx_ready=0;}
}
void FA_DiagnosticReceive(FollowApp *a,const uint8_t data[8],uint32_t received,uint32_t now) {
    FollowDiagnostic *r=&a->diagnostic;HeadingFaultSnapshot s;unsigned i;
    uint8_t part=(uint8_t)(data[0]&15U);uint16_t version;
    if(a->follow.role!=FOLLOW_ROLE_CHASSIS)return;
    if(data[0]==0xe3) {IT_Receive(&a->remote_trace,data,received,now);return;}
    if((data[0]&0xf0U)!=0xd0U||part>=FOLLOW_DIAG_PARTS||
       (uint32_t)(now-received)>FOLLOW_DIAG_QUEUE_MS)goto reject;
    if(!part) {r->rx_active=1;r->rx_next=0;r->rx_seq=data[1];r->rx_start=received;}
    if(!r->rx_active||part!=r->rx_next||data[1]!=r->rx_seq||
       (uint32_t)(now-r->rx_start)>FOLLOW_DIAG_ASSEMBLY_MS)goto reject;
    memcpy(r->incoming+6U*part,data+2,6);
    if(++r->rx_next<FOLLOW_DIAG_PARTS)return;
    r->rx_active=0;
    version=(uint16_t)((uint16_t)r->incoming[0]|((uint16_t)r->incoming[1]<<8));
    if((version!=1036U&&version!=1038U&&version!=1039U&&version!=1040U&&version!=1041U&&version!=1042U&&version!=1043U&&version!=1044U&&version!=1045U&&version!=1046U&&version!=1047U&&version!=1048U)||diag_get32(r->incoming+56)!=diag_crc(r->incoming,56)||
       r->incoming[2]>HEADING_ERROR||r->incoming[3]>HEADING_TEMPERATURE||
       r->incoming[4]>1||r->incoming[5]>2||r->incoming[6]>HEADING_TEMPERATURE||
       r->incoming[7]>3||
       (r->incoming[4]&&(r->incoming[2]!=HEADING_READY||r->incoming[3]!=HEADING_OK)))goto reject;
    if(r->seen&&diag_get32(r->incoming+8)==r->peer_boot) {
        uint32_t elapsed=(uint32_t)(diag_get32(r->incoming+12)-r->peer_uptime);
        /* Complete duplicate/out-of-order blocks must not make old data fresh.
         * A new boot marker starts a new diagnostic clock, never a RUN session. */
        if(!elapsed||elapsed>=0x80000000U)goto reject;
    }
    memset(&s,0,sizeof(s));s.valid=r->incoming[5];s.error=r->incoming[6];s.source=r->incoming[7];
    s.tick=diag_get32(r->incoming+16);
    for(i=0;i<3;i++) {
        s.raw.gyro[i]=diag_getfloat(r->incoming+20+4*i);
        s.raw.accel[i]=diag_getfloat(r->incoming+32+4*i);
    }
    s.raw.temperature=diag_getfloat(r->incoming+44);
    s.accel_norm=diag_getfloat(r->incoming+48);s.tilt_deg=diag_getfloat(r->incoming+52);
    if(s.valid==1) {
        for(i=0;i<3;i++)if(!isfinite(s.raw.gyro[i])||!isfinite(s.raw.accel[i]))goto reject;
        if(!isfinite(s.raw.temperature)||!isfinite(s.accel_norm)||!isfinite(s.tilt_deg))goto reject;
        /* source3 is a real no-sample IO/freshness failure: -1 is intentional. */
        if(s.source!=3&&(s.accel_norm<=0||s.tilt_deg<0||s.tilt_deg>180))goto reject;
    }
    /* Publish only a complete, internally coherent block. None of these
     * diagnostic fields renews peer_tick, sets zero, calibrates or arms motion. */
    r->version=version;r->state=r->incoming[2];r->error=r->incoming[3];r->healthy=r->incoming[4];
    r->peer_boot=diag_get32(r->incoming+8);r->peer_uptime=diag_get32(r->incoming+12);
    IT_RemoteExpect(&a->remote_trace,r->peer_boot);
    r->fault=s;r->received_tick=r->rx_start;r->seen=1;return;
reject:
    r->rx_active=0;++r->rejected;
}
void FA_PacketDiagnosticReset(FollowApp *a) {
    uint8_t *p=a->trace.context+1536;
    memset(p,0,128);memcpy(p,"PG43",4);p[4]=1;p[5]=a->follow.role;a->packet_run_session=0;
}
void FA_LinkPacket(FollowApp *a,uint32_t now,uint8_t out[8]) {
    AngleFollow *f=&a->follow;const Heading *h=&a->heading;
    uint8_t before=f->tx_seq,flags,expected,kind,healthy,evaluated=0;float relative=0;
    uint32_t reasons=0;uint8_t *p=a->trace.context+1536;
    if(f->state==AF_ACTIVE)a->packet_run_session=f->session;
    AF_Packet(f,h,now,out);
    if(f->role!=FOLLOW_ROLE_HANDHELD||!f->session||a->trace.frozen||(out[0]&7U)==7U)return;
    kind=(uint8_t)(f->state==AF_ACTIVE?1:
        (f->state==AF_FAULT&&f->fault&&f->fault!=AF_STOPPED&&a->packet_run_session==f->session?2:0));
    if(!kind||p[6])return;
    healthy=(uint8_t)Heading_Healthy(h,now);expected=healthy;
    if(h->state!=HEADING_READY)reasons|=1;if(!h->seen)reasons|=2;
    if(!isfinite(h->yaw))reasons|=4;if(!isfinite(h->rate))reasons|=8;
    if((uint32_t)(now-h->tick)>HEADING_MAX_GAP_MS)reasons|=16;
    if(!f->zero_valid)reasons|=32;if(f->state!=AF_ALIGN&&f->state!=AF_ACTIVE)reasons|=64;
    if(expected&&f->zero_valid&&(f->state==AF_ALIGN||f->state==AF_ACTIVE)) {
        relative=AF_Relative(f,h);evaluated=1;
        if(!isfinite(relative)||fabsf(relative)>FOLLOW_MAX_DEG)expected=0;
        else {expected|=2;if(f->state==AF_ACTIVE)expected|=4;}
        if(!isfinite(relative))reasons|=128;if(fabsf(relative)>FOLLOW_MAX_DEG)reasons|=256;
    }
    flags=(uint8_t)(out[0]&7U);if(expected!=flags)reasons|=512;
    memset(p,0,128);memcpy(p,"PG43",4);p[4]=1;p[5]=f->role;p[6]=1;p[7]=flags;
    IT_Put32(p+8,now);IT_Put32(p+12,h->tick);IT_Put32(p+16,now-h->tick);
    p[20]=h->state;p[21]=h->error;p[22]=h->seen;p[23]=healthy;p[24]=f->state;p[25]=f->zero_valid;
    p[26]=(uint8_t)(isfinite(h->yaw)!=0);p[27]=(uint8_t)(isfinite(h->rate)!=0);p[28]=evaluated;
    p[29]=(uint8_t)(evaluated&&isfinite(relative));p[30]=(uint8_t)(evaluated&&fabsf(relative)>FOLLOW_MAX_DEG);p[31]=expected;
    IT_Put32(p+32,f->session);IT_Put32(p+36,a->trace.boot);IT_Put32(p+40,a->trace.generation);IT_Put32(p+44,reasons);
    IT_PutFloat(p+48,h->yaw);IT_PutFloat(p+52,h->rate);IT_PutFloat(p+56,f->zero);IT_PutFloat(p+60,relative);
    IT_PutFloat(p+64,FOLLOW_MAX_DEG);IT_Put32(p+68,HEADING_MAX_GAP_MS);p[72]=before;p[73]=f->tx_seq;
    p[74]=f->command_phase;p[75]=f->peer_flags;memcpy(p+76,out,8);
    p[84]=h->fault.valid;p[85]=h->fault.error;p[86]=h->fault.source;p[87]=(uint8_t)h->diagnostic_live.branch;
    IT_PutFloat(p+88,h->tilt_deg);IT_PutFloat(p+92,h->estimated_tilt_deg);IT_PutFloat(p+96,f->actual);IT_PutFloat(p+100,f->target);
    IT_Put32(p+104,AF_PeerAge(f,now));IT_Put32(p+108,h->diagnostic_live.dt_ms);IT_Put32(p+112,h->diagnostic_live.flags);
    IT_Put32(p+116,f->run_tick);p[120]=kind;p[121]=f->fault;p[122]=(uint8_t)(a->packet_run_session==f->session);
}
void FA_DiagnosticTxReset(FollowApp *a) {a->diag_pending=0;a->diagnostic.tx_ready=0;}
void FA_DiagnosticTxService(FollowApp *a,uint32_t now) {
    if(a->diagnostic.tx_ready&&(uint32_t)(now-a->diagnostic.tx_tick)>FOLLOW_DIAG_ASSEMBLY_MS) {
        a->diagnostic.tx_ready=0;if(a->diag_pending_kind==1)a->diag_pending=0;
    }
    if(a->diag_pending&&((uint32_t)(now-a->diag_pending_tick)>FOLLOW_DIAG_ASSEMBLY_MS||
       a->diag_pending_generation!=a->trace.generation||a->diag_pending_boot!=a->trace.boot))a->diag_pending=0;
}
void FA_DiagnosticSubmitted(FollowApp *a,const uint8_t payload[8],uint8_t kind,uint32_t now) {
    memcpy(a->diag_pending_payload,payload,8);a->diag_pending=1;a->diag_pending_kind=kind;
    a->diag_pending_tick=now;a->diag_pending_generation=a->trace.generation;a->diag_pending_boot=a->trace.boot;
}
uint8_t FA_DiagnosticCompleted(FollowApp *a,const uint8_t payload[8],uint8_t status,uint32_t now) {
    uint8_t kind;FA_DiagnosticTxService(a,now);
    if(!a->diag_pending||memcmp(payload,a->diag_pending_payload,8))return 0;
    kind=a->diag_pending_kind;a->diag_pending=0;if(status!=1)return 0;
    if(kind==1) {
        if(!a->diagnostic.tx_ready||payload[0]!=(uint8_t)(0xd0U|a->diagnostic.tx_part)||payload[1]!=a->diagnostic.tx_seq)return 0;
        FA_DiagnosticSent(a);return 1;
    }
    if(kind==2&&a->trace.ready&&payload[0]==0xe3&&payload[1]==(uint8_t)a->trace.generation&&IT_Get16(payload+2)==a->trace.tx_offset) {
        IT_Sent(&a->trace,now);return 2;
    }
    return 0;
}
void FA_TraceTelemetrySent(FollowApp *a) {
    const uint8_t *w=a->view==13?(a->trace.ready?a->trace.wire:0):
        (a->view==14&&a->remote_trace.seen&&a->diagnostic.seen&&
         IT_Get32(a->remote_trace.wire+12)==a->diagnostic.peer_boot?a->remote_trace.wire:0);
    uint16_t length=w?IT_Length(w):0,chunks=(uint16_t)((length+53U)/54U);
    if(chunks)a->trace_cursor=(uint16_t)((a->trace_cursor+1U)%chunks);
}
void FA_ControlDiagnosticWrite(const FollowApp *a,const MP_Control *c,uint32_t now,uint8_t marker,uint8_t out[128]) {
    const AngleFollow *f=&a->follow;uint32_t flags;unsigned i;
    memset(out,0,128);memcpy(out,"CP42",4);out[4]=1;out[5]=f->role;out[6]=marker;out[7]=1;
    IT_Put32(out+8,now);out[12]=f->state;out[13]=f->fault;out[14]=f->stage;out[15]=f->settled;
    IT_Put32(out+16,f->session);IT_Put32(out+20,f->peer_session);IT_Put32(out+24,f->peer_tick);
    IT_Put32(out+28,AF_PeerAge(f,now));IT_Put32(out+32,f->start_tick);IT_Put32(out+36,f->run_tick);
    IT_Put32(out+40,f->rejected);IT_Put32(out+44,f->duplicates);IT_Put32(out+48,f->stale);IT_Put32(out+52,f->session_rejected);
    IT_PutFloat(out+56,f->target);IT_PutFloat(out+60,f->actual);IT_PutFloat(out+64,f->error);
    IT_PutFloat(out+68,f->rpm);IT_PutFloat(out+72,f->zero);IT_PutFloat(out+76,a->heading.yaw);IT_PutFloat(out+80,a->heading.rate);
    for(i=0;i<4;i++) {IT_Put16(out+84+2*i,(uint16_t)c->output[i]);IT_Put16(out+92+2*i,(uint16_t)c->feedback[i].rpm);}
    IT_Put16(out+100,c->setting);IT_Put16(out+102,c->speed);
    flags=f->zero_valid|((uint32_t)f->peer_seen<<1)|((uint32_t)f->command_seen<<2)|
        ((uint32_t)c->follow_armed<<3)|((uint32_t)a->local.enabled<<4)|((uint32_t)c->saturated<<5);
    IT_Put32(out+104,flags);out[108]=c->mode;out[109]=c->motion;out[110]=c->fault;out[111]=c->fresh;
    out[112]=a->heading.state;out[113]=a->heading.error;out[114]=f->peer_flags;out[115]=f->command_phase;
    IT_PutFloat(out+116,c->follow_target);IT_PutFloat(out+120,c->follow_bias);
    out[124]=c->selected;out[125]=c->estimator;out[126]=f->peer_seq;out[127]=f->tx_seq;
}
int FA_DumpPacket(FollowApp *a,const MP_Control *c,uint32_t now,uint8_t out[296],uint16_t *length) {
    const uint8_t *w=0;uint16_t total=0,n;uint32_t identity=0,generation=0,boot=0;
    if(!a->dump_mode)return 0;
    if(AF_Busy(&a->follow)||c->speed||c->follow_armed||a->local.enabled||a->recalibrate) {a->dump_mode=0;return 0;}
    if(a->dump_mode==1&&a->trace.ready)w=a->trace.wire;
    else if(a->dump_mode==2&&a->remote_trace.seen&&a->diagnostic.seen&&
            IT_Get32(a->remote_trace.wire+12)==a->diagnostic.peer_boot)w=a->remote_trace.wire;
    if(w) {
        total=IT_Length(w);identity=IT_Get32(w+total-4U);generation=IT_Get32(w+8);boot=IT_Get32(w+12);
        if(identity!=a->dump_identity||generation!=a->dump_generation||boot!=a->dump_boot) {
            a->dump_offset=0;a->dump_identity=identity;a->dump_generation=generation;a->dump_boot=boot;
        }
        if(a->dump_offset>=total)a->dump_offset=0;
        n=(uint16_t)(total-a->dump_offset);if(n>256U)n=256U;
    } else {
        if(a->dump_wait_seen&&(uint32_t)(now-a->dump_wait_tick)<1000U)return 0;
        if(a->dump_mode==2&&a->remote_trace.header_ready) {
            total=a->remote_trace.length;generation=a->remote_trace.candidate_generation;boot=a->remote_trace.candidate_boot;
        }
        n=0;
    }
    memset(out,0,36);memcpy(out,"IMU2\xda\x7a\x42\xa5",8);out[8]=1;
    out[9]=(uint8_t)(a->dump_mode==2?FOLLOW_ROLE_HANDHELD:a->follow.role);out[10]=(uint8_t)(w?1:0);
    IT_Put32(out+12,total);IT_Put32(out+16,w?a->dump_offset:(a->dump_mode==2&&a->remote_trace.header_ready?a->remote_trace.next:0));IT_Put16(out+20,n);
    IT_Put32(out+24,identity);IT_Put32(out+28,generation);IT_Put32(out+32,boot);
    if(n)memcpy(out+36,w+a->dump_offset,n);IT_Put32(out+36+n,IT_Crc(out,36U+n));
    a->dump_pending_status=(uint8_t)(w?1:0);a->dump_pending_length=n;*length=(uint16_t)(40U+n);return 1;
}
void FA_DumpSent(FollowApp *a,uint32_t now) {
    if(a->dump_pending_status)a->dump_offset=(uint16_t)(a->dump_offset+a->dump_pending_length);
    else {a->dump_wait_seen=1;a->dump_wait_tick=now;}
}
void FA_Telemetry(const FollowApp *a,const MP_Control *c,uint32_t now,float d[25]) {
    const AngleFollow *f=&a->follow;unsigned i;
    MP_Telemetry(c,d);
    if(a->view==19) {
        memset(d,0,25*sizeof(float));
        d[0]=f->track_target_rate;d[1]=f->track_feedforward_rpm;
        d[2]=f->raw_rpm;d[3]=f->rpm;
        d[4]=((float)c->feedback[0].rpm+c->feedback[1].rpm+c->feedback[2].rpm+c->feedback[3].rpm)*.25f;
        d[5]=(float)(f->track_control_active&&f->track_brake);
        d[6]=(float)(c->selected+1U);d[7]=(float)f->role;
        d[8]=(float)c->fault;d[9]=(float)f->fault;d[10]=(float)f->state;
        d[11]=f->target;d[12]=f->error;
        d[13]=(float)c->feedback[0].rpm;d[14]=(float)c->feedback[1].rpm;d[15]=(float)c->feedback[2].rpm;
        d[16]=(float)FOLLOW_VERSION;d[17]=(float)c->mode;d[18]=(float)f->stage;d[19]=(float)c->setting;
        d[20]=(float)a->heading.state;d[21]=(float)AF_PeerAge(f,now);d[22]=(float)a->heading.error;
        d[23]=(float)c->feedback[3].rpm;d[24]=20;return;
    }
    if(a->view==18) {
        const AF_SmoothParameters *p=&f->smooth_parameters;
        memset(d,0,25*sizeof(float));
        d[0]=p->accel;d[1]=p->decel;d[2]=p->jerk;d[3]=p->response;
        d[4]=p->lookahead_s*1000;d[5]=p->finish_s*1000;
        d[6]=(float)(c->selected+1U);d[7]=(float)f->smooth_enabled;
        d[8]=(float)c->fault;d[9]=(float)f->fault;d[10]=(float)f->state;d[11]=(float)f->role;
        d[13]=1;d[15]=104801; /* Target-rate feedforward and active reversal braking. */
        d[16]=(float)FOLLOW_VERSION;d[17]=(float)c->mode;d[18]=(float)f->stage;d[19]=(float)c->setting;
        d[20]=(float)a->heading.state;
        d[21]=(float)(a->local.enabled?LA_LeaseRemaining(&a->local,now):AF_PeerAge(f,now));
        d[22]=(float)a->heading.error;
        d[23]=(float)(a->local.enabled?LA_RunRemaining(&a->local,f,now):AF_RunRemaining(f,now));
        d[24]=19;return;
    }
    if(a->view==17) {
        memset(d,0,25*sizeof(float));
        d[0]=(float)f->smooth_enabled;d[1]=(float)f->smooth_phase;
        d[2]=f->raw_rpm;d[3]=f->rpm;d[4]=f->smooth_accel;d[5]=f->normal_output_scale;
        d[6]=(float)(c->selected+1U);d[7]=(float)(a->local.enabled?a->local.zero_valid:f->zero_valid);
        d[8]=(float)c->fault;d[9]=(float)f->fault;d[10]=(float)f->state;
        d[11]=f->error;d[12]=a->heading.rate;
        d[13]=f->smooth_parameters.accel;d[14]=f->smooth_parameters.decel;d[15]=f->smooth_parameters.jerk;
        d[16]=(float)FOLLOW_VERSION;d[17]=(float)c->mode;d[18]=(float)f->stage;d[19]=(float)c->setting;
        d[20]=(float)a->heading.state;
        d[21]=(float)(a->local.enabled?LA_LeaseRemaining(&a->local,now):AF_PeerAge(f,now));
        d[22]=(float)a->heading.error;
        d[23]=(float)(a->local.enabled?LA_RunRemaining(&a->local,f,now):AF_RunRemaining(f,now));
        d[24]=18;return;
    }
    if(a->view==16) {
        const IMUTraceRemote *r=&a->remote_trace;
        memset(d,0,25*sizeof(float));d[0]=a->trace.armed;d[1]=a->trace.triggered;d[2]=a->trace.frozen;d[3]=a->trace.ready;
        d[4]=(float)(a->trace.generation&65535U);d[5]=(float)(a->trace.generation>>16);d[6]=(float)(c->selected+1U);
        d[7]=a->trace.tx_offset;d[8]=a->trace.length;d[9]=r->seen;d[10]=r->active;d[11]=r->next;d[12]=r->length;
        d[13]=(float)(r->rejected&65535U);d[14]=(float)(r->candidate_generation&65535U);d[15]=(float)(r->candidate_generation>>16);
        d[16]=FOLLOW_VERSION;d[17]=c->mode;d[18]=r->verifying;d[19]=r->publishing;d[20]=r->header_ready;
        d[21]=(float)(r->duplicates&65535U);d[22]=(float)(r->conflicts&65535U);d[23]=(float)(r->crc_bad&65535U);d[24]=17;return;
    }
    if(a->view==15) {
        const IMUTraceRemote *r=&a->remote_trace;
        uint8_t same_boot=(uint8_t)(r->seen&&a->diagnostic.seen&&IT_Get32(r->wire+12)==a->diagnostic.peer_boot);
        uint32_t gen=same_boot?IT_Get32(r->wire+8):0;
        memset(d,0,25*sizeof(float));
        d[0]=(float)(a->trace.generation&65535U);d[1]=(float)(a->trace.generation>>16);
        d[2]=(float)a->trace.ready;d[3]=(float)a->trace.count;
        d[4]=(float)(gen&65535U);d[5]=(float)(gen>>16);d[6]=(float)(c->selected+1U);
        d[7]=(float)same_boot;d[8]=(float)c->fault;d[9]=(float)f->fault;d[10]=(float)f->state;
        d[11]=(float)f->role;d[12]=(float)(a->diagnostic.peer_uptime&65535U);
        d[13]=(float)(a->diagnostic.peer_uptime>>16);d[14]=(float)(a->diagnostic.peer_boot&65535U);
        d[15]=(float)(a->diagnostic.peer_boot>>16);d[16]=(float)FOLLOW_VERSION;d[17]=(float)c->mode;
        d[18]=(float)(a->trace.boot&65535U);d[19]=(float)(a->trace.boot>>16);
        d[20]=(float)a->heading.state;d[21]=(float)a->heading.error;
        d[22]=(float)a->trace.armed;d[23]=(float)r->rejected;d[24]=16;return;
    }
    if(a->view==13||a->view==14) {
        const uint8_t *w=a->view==13?(a->trace.ready?a->trace.wire:0):
                          (a->remote_trace.seen&&a->diagnostic.seen&&
                           IT_Get32(a->remote_trace.wire+12)==a->diagnostic.peer_boot?a->remote_trace.wire:0);
        IT_Page(w,a->trace_cursor,d,a->view==13?14U:15U,FOLLOW_VERSION);
        d[6]=(float)(c->selected+1U);d[17]=(float)c->mode;return;
    }
    if(!a->view)return;
    if(a->view==11||a->view==12) {
        const FollowDiagnostic *r=&a->diagnostic;const HeadingFaultSnapshot *s=&r->fault;
        float age=r->seen?(float)(uint32_t)(now-r->received_tick):-1.0f;
        float status=r->seen?((uint32_t)(now-r->received_tick)>FOLLOW_DIAG_FRESH_MS?2.0f:1.0f):0.0f;
        float norm=s->valid&&isfinite(s->accel_norm)?s->accel_norm:-1.0f;
        float tilt=s->valid&&isfinite(s->tilt_deg)?s->tilt_deg:-1.0f;
        memset(d,0,25*sizeof(float));d[6]=(float)(c->selected+1U);d[8]=(float)c->fault;
        d[16]=(float)FOLLOW_VERSION;d[17]=(float)c->mode;
        d[22]=(float)(s->tick&0xffffU);d[23]=(float)(s->tick>>16);
        if(a->view==11) {
            d[0]=r->seen?(float)r->state:-1;d[1]=r->seen?(float)r->error:-1;
            d[2]=(float)r->healthy;d[3]=(float)s->valid;d[4]=(float)s->error;d[5]=(float)r->version;
            d[7]=(float)f->role;d[9]=(float)f->fault;d[10]=(float)f->state;d[11]=age;
            d[12]=norm;d[13]=tilt;d[14]=isfinite(s->raw.temperature)?s->raw.temperature:0;
            d[18]=(float)(r->peer_boot&0xffffU);d[19]=(float)(r->peer_boot>>16);
            d[20]=status;d[21]=(float)AF_PeerAge(f,now);d[24]=12;
        } else {
            for(i=0;i<3;i++) {
                d[i]=isfinite(s->raw.gyro[i])?s->raw.gyro[i]:0;
                d[12+i]=isfinite(s->raw.accel[i])?s->raw.accel[i]:0;
            }
            d[3]=age;d[4]=(float)(r->peer_boot&0xffffU);d[5]=(float)(r->peer_boot>>16);
            d[7]=norm;d[9]=(float)s->valid;d[10]=(float)s->error;d[11]=tilt;
            d[15]=isfinite(s->raw.temperature)?s->raw.temperature:0;d[18]=(float)s->source;d[19]=status;
            d[20]=r->seen?(float)r->state:-1;d[21]=r->seen?(float)r->error:-1;d[24]=13;
        }
        return;
    }
    if(a->view==9) {
        /* Transport counters are filled by main; this layer stays peripheral-free. */
        for(i=0;i<6;i++)d[i]=0;
        d[7]=(float)f->role;d[9]=(float)f->fault;d[10]=(float)f->state;
        d[11]=(float)AF_PeerAge(f,now);d[12]=(float)f->peer_flags;d[13]=(float)f->peer_seq;
        d[14]=(float)(f->session&0xffffU);d[15]=(float)(f->session>>16);
        d[18]=d[19]=d[20]=d[21]=d[23]=0;d[22]=(float)(f->stale&0xffffU);d[24]=10;
        return;
    }
    if(a->view==10) {
        d[0]=f->kp;d[1]=f->kd;d[2]=f->tolerance;d[7]=f->exit_tolerance;
        d[3]=(float)(f->rejected&0xffffU);d[4]=(float)(f->duplicates&0xffffU);
        d[5]=(float)(f->session_rejected&0xffffU);
        d[9]=(float)f->fault;d[10]=(float)f->state;d[11]=(float)f->role;
        d[12]=a->remote_friction_raw;d[13]=MP_FRICTION_MAX_RAW;
        d[14]=MP_FRICTION_FULL_RPM;d[15]=MP_FRICTION_ZERO_RPM;
        d[18]=(float)f->stage;d[20]=(float)a->heading.state;
        d[21]=(float)AF_PeerAge(f,now);d[22]=(float)a->heading.error;
        d[23]=(float)AF_RunRemaining(f,now);d[24]=11;
        return;
    }
    if(a->view==8) {
        /* New page: never repurpose existing SETUP/LOCAL/IMU channel meanings. */
        d[0]=f->kp;d[1]=f->kd;d[2]=f->tolerance;d[7]=f->exit_tolerance;
        d[9]=(float)f->stage;d[10]=(float)f->role;d[11]=a->heading.tilt_deg;
        d[12]=a->local.friction_raw;d[13]=MP_FRICTION_MAX_RAW;
        d[14]=MP_FRICTION_FULL_RPM;d[15]=MP_FRICTION_ZERO_RPM;
        d[18]=(float)f->state;d[20]=(float)a->heading.state;d[21]=(float)a->heading.error;
        d[22]=(float)a->local.zero_valid;d[23]=c->follow_bias;d[24]=9;
        return;
    }
    if(a->view==7) {
        d[0]=f->target;d[1]=a->local.zero_valid?f->actual:0;d[2]=a->local.zero_valid?f->error:0;
        d[7]=(float)a->local.zero_valid;d[9]=(float)f->fault;d[10]=(float)f->state;
        d[11]=a->heading.rate;
        for(i=0;i<4;i++)d[12+i]=(f->stage==AF_SINGLE&&i!=c->selected)?0:MP_YAW_CW_SIGN*f->rpm;
        d[18]=(float)f->stage;d[20]=(float)a->heading.state;
        d[21]=(float)LA_LeaseRemaining(&a->local,now);d[22]=(float)a->heading.error;
        d[23]=(float)LA_RunRemaining(&a->local,f,now);d[24]=8;
        return;
    }
    if(a->view==6) {
        const Heading *h=&a->heading;const HeadingFaultSnapshot *s=&h->fault;
        for(i=0;i<3;i++) {
            d[i]=isfinite(s->raw.gyro[i])?s->raw.gyro[i]:0;
            d[12+i]=isfinite(s->raw.accel[i])?s->raw.accel[i]:0;
        }
        d[7]=s->valid?s->accel_norm:-1;d[9]=(float)s->valid;d[10]=(float)s->error;
        d[11]=s->valid?s->tilt_deg:-1;
        d[15]=isfinite(s->raw.temperature)?s->raw.temperature:0;
        d[18]=(float)s->source;d[20]=(float)h->state;d[21]=(float)h->error;
        /* Exact 32-bit failure tick via two 16-bit floats, even after hours.
         * tick_ms = I23 * 65536 + I22. No float timestamp precision loss. */
        d[22]=(float)(s->tick&0xffffU);d[23]=(float)(s->tick>>16);d[24]=7;
        return;
    }
    if(a->view==4||a->view==5) {
        const Heading *h=&a->heading;float variance[3];uint8_t mask;
        mask=Heading_WindowVariance(h,variance);
        if(a->view==5)memcpy(variance,h->rejected.variance,sizeof(variance));
        for(i=0;i<3;i++) {
            d[i]=variance[i];d[12+i]=sqrtf(fmaxf(variance[i],0.0f));
        }
        d[7]=(float)(a->view==4?h->samples:h->rejected.samples);
        d[9]=(float)h->resets;d[10]=(float)h->reset_reason;
        d[11]=HEADING_CAL_VARIANCE_MAX;d[15]=(float)h->variance_rejects;
        d[18]=(float)h->rejected.axis_mask;d[20]=(float)h->state;d[21]=(float)h->error;
        d[22]=(float)(a->view==4?h->cal_ms:h->rejected.ms);
        d[23]=a->view==4?(float)mask:
            (h->variance_rejects?(float)(uint32_t)(now-h->rejected.tick):-1.0f);
        d[24]=a->view==4?5.0f:6.0f;
        return;
    }
    if(a->view==3) {
        const Heading *h=&a->heading;
        d[0]=h->raw.gyro[0];d[1]=h->raw.gyro[1];d[2]=h->raw.gyro[2];
        d[7]=sqrtf(h->raw.accel[0]*h->raw.accel[0]+h->raw.accel[1]*h->raw.accel[1]+h->raw.accel[2]*h->raw.accel[2]);
        d[9]=(float)h->resets;d[10]=(float)h->reset_reason;d[11]=h->tilt_deg;
        d[12]=h->raw.accel[0];d[13]=h->raw.accel[1];d[14]=h->raw.accel[2];
        d[15]=h->temperature;d[18]=(float)h->total_samples;
        d[20]=(float)h->state;d[21]=(float)h->error;d[22]=(float)h->cal_ms;
        d[23]=(float)a->gyro_events;d[24]=4;
        return;
    }
    if(a->view==2) {
        d[0]=f->kp;d[1]=f->kd;d[2]=f->tolerance;d[7]=f->exit_tolerance;
        d[9]=(float)f->stage;d[10]=(float)f->role;d[11]=a->heading.tilt_deg;
        d[12]=a->heading.bias[0];d[13]=a->heading.bias[1];d[14]=a->heading.bias[2];
        d[15]=a->heading.temperature;d[18]=(float)f->state;
        d[20]=(float)c->rejected;d[21]=(float)f->rejected;
        d[22]=(float)a->heading.cal_ms;d[23]=(float)(f->seed!=0);d[24]=3;
        return;
    }
    d[0]=f->role==FOLLOW_ROLE_HANDHELD?(busy(f)?f->actual:a->heading.yaw):f->target;
    d[1]=busy(f)?f->actual:a->heading.yaw;d[2]=f->error;
    d[7]=(float)f->role;d[9]=(float)f->fault;d[10]=(float)f->state;d[11]=a->heading.rate;
    for(i=0;i<4;i++)d[12+i]=(f->stage==AF_SINGLE&&i!=c->selected)?0:MP_YAW_CW_SIGN*f->rpm;
    d[18]=(float)f->stage;d[20]=(float)a->heading.state;
    d[21]=(float)AF_PeerAge(f,now);d[22]=(float)a->heading.error;d[23]=f->kp;d[24]=2;
}
