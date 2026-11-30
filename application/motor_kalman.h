#ifndef MOTOR_KALMAN_H
#define MOTOR_KALMAN_H
#include <stdint.h>

/* Rotor-side units internally: rad, rad/s, seconds. Conservative starting
 * values for an experiment, NOT identified M3508 noise statistics.
 * Q is continuous white angular-acceleration spectral density (rad^2/s^3).
 * R uses encoder-count and RPM standard deviations, squared by the code. */
#define MK_ENCODER_COUNTS 8192U
#define MK_ACCEL_NOISE 300.0f
#define MK_ANGLE_STD_COUNTS 4.0f
#define MK_SPEED_STD_RPM 30.0f
#define MK_MAX_GAP_MS 5U

typedef struct {
    /* angle is relative to the latest measured encoder origin. Rebasing
     * prevents long-running accumulated-angle float precision loss. */
    float angle,omega,p00,p01,p11;
    uint32_t sequence,cycles,tick;
    uint16_t encoder;
    uint8_t ready;
} MotorKalman;

void MK_Reset(MotorKalman *s);
/* 0 duplicate/zero-time frame; 1 update; 2 initialize/resync; -1 invalid.
 * cycles comes from DWT CYCCNT at CAN receipt. clock_hz=0 is a host-test
 * fallback using millisecond ticks; firmware sets the actual core clock. */
int MK_Update(MotorKalman *s,uint16_t encoder,int16_t rpm,uint32_t tick,
              uint32_t sequence,uint32_t cycles,uint32_t clock_hz);
float MK_Rpm(const MotorKalman *s);
#endif
