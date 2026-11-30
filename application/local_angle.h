#ifndef LOCAL_ANGLE_H
#define LOCAL_ANGLE_H
#include "angle_follow.h"

/* Bounded single-board bench session. Speed remains the user's RPM ceiling.
 * A KEEP only renews an already authorized session; it never starts motion. */
#define LOCAL_LEASE_MS 1000U
#define LOCAL_RUN_MS 70000U
#define LOCAL_MAX_RPM 1000U
#define LOCAL_MAX_DEG 1800.0f
/* With the unchanged 450deg/s gyro guard, 200ms is at most90 degrees.
 * A larger observation gap cannot preserve a trustworthy turn count. */
#define LOCAL_TRACK_MAX_MS 200U
enum { LA_LEASE_EXPIRED=9, LA_RUN_TIMEOUT=10, LA_LIMIT=11, LA_TRACK_LOST=15 };
typedef struct {
    uint8_t enabled,zero_valid,keep_seen;
    uint32_t keep_tick,start_tick;
    uint32_t sample_tick;
    float last_yaw,accumulated;
    float friction_raw; /* Manual low-speed feedforward; LA_Reset defaults to OFF. */
} LocalAngle;
void LA_Reset(LocalAngle *l);
int LA_Zero(LocalAngle *l,AngleFollow *f,const Heading *h,uint32_t now);
int LA_Target(LocalAngle *l,AngleFollow *f,float target);
int LA_Keep(LocalAngle *l,AngleFollow *f,uint32_t now);
int LA_Start(LocalAngle *l,AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed);
void LA_Step(LocalAngle *l,AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed);
uint32_t LA_LeaseRemaining(const LocalAngle *l,uint32_t now);
uint32_t LA_RunRemaining(const LocalAngle *l,const AngleFollow *f,uint32_t now);
#endif
