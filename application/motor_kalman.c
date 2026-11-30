/* Based on RoboWalker 05/06 Kalman teaching equations: constant velocity,
 * angle+speed observations, Joseph covariance update. Specialized 2x2 C
 * implementation; no C++ matrix framework or motor-specific tuning copied. */
#include "motor_kalman.h"
#include <string.h>

#define MK_PI 3.14159265358979323846f
#define MK_RPM_TO_RAD (2.0f*MK_PI/60.0f)
#define MK_COUNT_TO_RAD (2.0f*MK_PI/(float)MK_ENCODER_COUNTS)

static float magnitude(float x) {return x<0?-x:x;}
static int bounded(float x) {return x==x&&x<1.0e20f&&x> -1.0e20f;}
static float angle_variance(void) {
    float sd=MK_ANGLE_STD_COUNTS*MK_COUNT_TO_RAD;return sd*sd;
}
static float speed_variance(void) {
    float sd=MK_SPEED_STD_RPM*MK_RPM_TO_RAD;return sd*sd;
}
void MK_Reset(MotorKalman *s) {memset(s,0,sizeof(*s));}
static int seed(MotorKalman *s,uint16_t encoder,int16_t rpm,uint32_t tick,
                uint32_t sequence,uint32_t cycles) {
    MK_Reset(s);s->encoder=encoder;s->omega=(float)rpm*MK_RPM_TO_RAD;
    s->p00=angle_variance();s->p11=speed_variance();
    s->sequence=sequence;s->cycles=cycles;s->tick=tick;s->ready=1;
    return 2;
}
/* Scalar measurement updates are equivalent to the 2-observation update
 * for diagonal R. Each uses Joseph form and explicitly symmetric P. */
static int correct(MotorKalman *s,float measurement,float variance,int speed) {
    float h0=speed?0.0f:1.0f,h1=speed?1.0f:0.0f;
    float innovation=measurement-(h0*s->angle+h1*s->omega);
    float v0=s->p00*h0+s->p01*h1,v1=s->p01*h0+s->p11*h1;
    float denominator=h0*v0+h1*v1+variance,k0,k1;
    float m00,m01,m10,m11,t00,t01,t10,t11,p00,p01,p10,p11;
    if(!bounded(denominator)||denominator<=0)return 0;
    k0=v0/denominator;k1=v1/denominator;
    s->angle+=k0*innovation;s->omega+=k1*innovation;
    m00=1.0f-k0*h0;m01=-k0*h1;m10=-k1*h0;m11=1.0f-k1*h1;
    t00=m00*s->p00+m01*s->p01;t01=m00*s->p01+m01*s->p11;
    t10=m10*s->p00+m11*s->p01;t11=m10*s->p01+m11*s->p11;
    p00=t00*m00+t01*m01+k0*variance*k0;
    p01=t00*m10+t01*m11+k0*variance*k1;
    p10=t10*m00+t11*m01+k1*variance*k0;
    p11=t10*m10+t11*m11+k1*variance*k1;
    s->p00=p00;s->p01=0.5f*(p01+p10);s->p11=p11;
    return bounded(s->angle)&&bounded(s->omega)&&bounded(p00)&&
           bounded(s->p01)&&bounded(p11)&&p00>0&&p11>0&&
           s->p01*s->p01<=p00*p11*1.001f+1.0e-12f;
}
int MK_Update(MotorKalman *s,uint16_t encoder,int16_t rpm,uint32_t tick,
              uint32_t sequence,uint32_t cycles,uint32_t clock_hz) {
    float dt,raw_omega=(float)rpm*MK_RPM_TO_RAD,delta_angle;
    float p00,p01,p11,q=MK_ACCEL_NOISE;
    int delta;
    if(encoder>=MK_ENCODER_COUNTS) {MK_Reset(s);return -1;}
    if(!s->ready)return seed(s,encoder,rpm,tick,sequence,cycles);
    if(sequence==s->sequence)return 0;
    if((uint32_t)(tick-s->tick)>MK_MAX_GAP_MS)
        return seed(s,encoder,rpm,tick,sequence,cycles);
    dt=clock_hz?(float)(uint32_t)(cycles-s->cycles)/(float)clock_hz:
                 (float)(uint32_t)(tick-s->tick)*0.001f;
    if(dt==0) {
        /* A stopped hardware cycle counter must never freeze a seemingly
         * valid speed estimate while the real motor changes speed. */
        if(clock_hz&&(uint32_t)(tick-s->tick)>0U) {MK_Reset(s);return -1;}
        return 0;
    }
    if(!bounded(dt)||dt>(float)MK_MAX_GAP_MS*0.001f||dt<0.00005f||
       magnitude(raw_omega)*dt>MK_PI*0.8f||magnitude(s->omega)*dt>MK_PI*0.8f)
        return seed(s,encoder,rpm,tick,sequence,cycles);
    delta=(int)encoder-(int)s->encoder;
    if(delta>(int)MK_ENCODER_COUNTS/2)delta-=(int)MK_ENCODER_COUNTS;
    else if(delta< -(int)MK_ENCODER_COUNTS/2)delta+=(int)MK_ENCODER_COUNTS;
    delta_angle=(float)delta*MK_COUNT_TO_RAD;
    /* A=[[1,dt],[0,1]], Q=q*[[dt^3/3,dt^2/2],[dt^2/2,dt]]. */
    s->angle+=dt*s->omega;
    p00=s->p00+2.0f*dt*s->p01+dt*dt*s->p11+q*dt*dt*dt/3.0f;
    p01=s->p01+dt*s->p11+q*dt*dt/2.0f;p11=s->p11+q*dt;
    s->p00=p00;s->p01=p01;s->p11=p11;
    if(!correct(s,delta_angle,angle_variance(),0)||
       !correct(s,raw_omega,speed_variance(),1)) {MK_Reset(s);return -1;}
    s->angle-=delta_angle; /* Shift origin, not accumulated unbounded angle. */
    s->encoder=encoder;s->sequence=sequence;s->cycles=cycles;s->tick=tick;
    return 1;
}
float MK_Rpm(const MotorKalman *s) {return s->ready?s->omega/MK_RPM_TO_RAD:0.0f;}
