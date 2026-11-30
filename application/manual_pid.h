#ifndef MANUAL_PID_H
#define MANUAL_PID_H
#include <stdint.h>
#include "motor_kalman.h"
#include "follow_config.h"
#define MP_WHEELS 4
#define MP_SPEED_MAX 4000
#define MP_CURRENT_LIMIT 4000.0f /* C620 raw units; ~4.88 A. */
/* Optional LOCAL low-speed current bias; manually calibrated, OFF by default.
 * Full through 80 rotor RPM, tapered to zero at 160 RPM; never a speed floor. */
#define MP_FRICTION_MAX_RAW 600.0f
#define MP_FRICTION_FULL_RPM 80.0f
#define MP_FRICTION_ZERO_RPM 160.0f
#define MP_FRICTION_SLEW_RAW_MS 3.0f
#define MP_FEEDBACK_MS 100U
#define MP_FOLLOW_BRAKE_LIMIT_RAW 1200.0f
#define MP_FOLLOW_BRAKE_SLEW_RAW_MS 3.0f
#define MP_FOLLOW_BRAKE_ZERO_RPM 5.0f
#define MP_TELEMETRY_CHANNELS 25
#define MP_TELEMETRY_MS 125U /* 104 bytes / 125ms at 9600 8N1. */
#define MP_EST_LPF 0U
#define MP_EST_KALMAN 1U
#define MP_AVERAGE_BUCKET_MS 125U
#define MP_AVERAGE_BUCKETS 40U /* 40 complete buckets = rolling 5000 ms. */
#define MP_FILTER_DEFAULT_MS 5U
#define MP_FILTER_MAX_MS 30U
#define MP_MODE_SINGLE 0U
#define MP_MODE_ALL 1U
#define MP_MODE_KEYBOARD 2U
#define MP_MODE_FOLLOW 3U
#define MP_KEY_LEASE_MS 500U
/* Raw CAN RPM signs, always in ID1,ID2,ID3,ID4 order.
 * 2026-10-21 physical check: old Q/all-positive is CLOCKWISE, not CCW.
 * Yaw is clockwise-positive. Share this sign with follow output/telemetry.
 * Left follows the photographed X roller layout; right is its inverse.
 * The previous {-1,1,-1,1} experiment is now named BACKWARD explicitly. */
#define MP_YAW_CW_SIGN 1
#define MP_CW_SIGNS {MP_YAW_CW_SIGN,MP_YAW_CW_SIGN,MP_YAW_CW_SIGN,MP_YAW_CW_SIGN}
#define MP_CCW_SIGNS {-MP_YAW_CW_SIGN,-MP_YAW_CW_SIGN,-MP_YAW_CW_SIGN,-MP_YAW_CW_SIGN}
#define MP_BACKWARD_SIGNS {-1,1,-1,1}
#define MP_LEFT_SIGNS {-1,-1,1,1}
#define MP_MOTION_STOP 0U
#define MP_MOTION_FORWARD 1U
#define MP_MOTION_BACKWARD 2U
#define MP_MOTION_LEFT 3U
#define MP_MOTION_RIGHT 4U
#define MP_MOTION_CCW 5U
#define MP_MOTION_CW 6U
#define MP_INITIAL_GAINS {{9.5f,0.35f,0.01f},{12.0f,0.25f,0.01f},{12.0f,0.01f,0.02f},{10.0f,0.008f,0.15f}}
typedef struct { float kp,ki,kd; } MP_Gain;
typedef struct { float integral,derivative,last; uint8_t ready; } MP_PID;
typedef struct {
    int16_t rpm; uint32_t tick; uint8_t seen;
    uint16_t encoder;
    uint32_t sequence,cycles;
} MP_Feedback;
/* Display only: average the filtered measurement, independently for each wheel.
 * Complete 125 ms buckets give a 5 s window without a large 1 ms sample buffer. */
typedef struct {
    float history[MP_WHEELS][MP_AVERAGE_BUCKETS];
    float partial_sum[MP_WHEELS],value[MP_WHEELS];
    uint16_t partial_ms[MP_WHEELS];
    uint8_t next[MP_WHEELS],count[MP_WHEELS];
} MP_Average;
typedef struct {
    MP_Gain gain[4]; MP_PID pid[4]; MP_Feedback feedback[4];
    int8_t direction[4]; int16_t output[4];
    uint16_t speed; uint8_t selected,fault,fresh,saturated;
    uint8_t mode,motion,leased,last_motion;
    uint16_t setting;
    uint32_t key_tick;
    uint32_t rejected;
    float filtered[4];
    uint16_t filter_ms;
    uint8_t filter_ready;
    MP_Average average;
    MotorKalman kalman[MP_WHEELS];
    uint32_t sample_clock_hz;
    uint8_t estimator;
    float follow_target; /* Raw signed rotor RPM, shared by pure yaw wheels. */
    float follow_friction,follow_bias; /* Configured magnitude / ramped signed raw current. */
    float follow_normal_scale; /* 1046 normal finish/reversal only; default 1. */
    uint8_t follow_members,follow_armed,follow_brake;
} MP_Control;
void MP_Init(MP_Control *c);
void MP_Stop(MP_Control *c, uint8_t fault);
int MP_Command(MP_Control *c,const char *line,uint32_t now);
void MP_Step(MP_Control *c,uint32_t now,uint32_t elapsed_ms,uint8_t key_down);
void MP_Telemetry(const MP_Control *c,float data[MP_TELEMETRY_CHANNELS]);
void MP_FollowTarget(MP_Control *c,float raw_rpm,uint8_t members);
void MP_FollowBrake(MP_Control *c,uint8_t members);
#endif
