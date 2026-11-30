#ifndef FOLLOW_CONFIG_H
#define FOLLOW_CONFIG_H

/* Separate build targets; never select the hardware role from serial input. */
#define FOLLOW_VERSION 1048U
#define FOLLOW_ROLE_CHASSIS 1U
#define FOLLOW_ROLE_HANDHELD 2U
#ifndef FOLLOW_ROLE
#define FOLLOW_ROLE FOLLOW_ROLE_CHASSIS
#endif
#if FOLLOW_ROLE != FOLLOW_ROLE_CHASSIS && FOLLOW_ROLE != FOLLOW_ROLE_HANDHELD
#error Invalid FOLLOW_ROLE
#endif

/* Dedicated CAN2 bus, standard 8-byte DATA frames, 1 Mbit/s.
 * These are this project's new protocol IDs, not DJI motor IDs. */
#define FOLLOW_CAN_COMMAND 0x310U
#define FOLLOW_CAN_SAMPLE  0x311U
#define FOLLOW_CAN_DIAG    0x312U
/* Read-only diagnostics are best effort; never a control heartbeat. */
#define FOLLOW_DIAG_MS 20U
#define FOLLOW_DIAG_PARTS 10U
#define FOLLOW_DIAG_BYTES 60U
#define FOLLOW_DIAG_ASSEMBLY_MS 500U
#define FOLLOW_DIAG_QUEUE_MS 200U
#define FOLLOW_DIAG_FRESH_MS 1000U
#define FOLLOW_CAN_MS 10U
#define FOLLOW_TIMEOUT_MS 150U
#define FOLLOW_ALIGN_MS 2000U
#define FOLLOW_RX_MAX_AGE_MS 20U
#define FOLLOW_RUN_MS 60000U
#define FOLLOW_MAX_RPM 1000U
#define FOLLOW_MAX_DEG 180.0f
#define FOLLOW_MAX_RATE 450.0f
/* Opt-in normal-motion shaping; emergency stops never pass through this. */
#define FOLLOW_SMOOTH_ACCEL 200.0f
#define FOLLOW_SMOOTH_DECEL 300.0f
#define FOLLOW_SMOOTH_JERK 3000.0f
#define FOLLOW_SMOOTH_RESPONSE 8.0f
#define FOLLOW_SMOOTH_LOOKAHEAD_S 0.15f
#define FOLLOW_SMOOTH_FINISH_S 0.15f
/* Reversal output withdrawal/recovery is independent of the arrival tail.
 * Measured near-stop and an exact-zero PID boundary remain mandatory. */
#define FOLLOW_SMOOTH_REVERSE_S 0.05f
/* 1048 FOLLOW/ALL tracking only. Rotor RPM per chassis deg/s is an explicit
 * engineering estimate from existing logs, not a learned/calibrated geometry. */
#define FOLLOW_TRACK_RPM_PER_DPS 14.5f
#define FOLLOW_TRACK_FF_GAIN 0.7f
#define FOLLOW_TRACK_FF_CAP_SHARE 0.75f
#define FOLLOW_TRACK_RATE_TAU_MS 20.0f
#define FOLLOW_TRACK_RATE_FRESH_MS 30U
#define FOLLOW_TRACK_SOURCE_MOVING_DPS 3.0f
#define FOLLOW_TRACK_REVERSE_DPS 8.0f
#define FOLLOW_TRACK_INTENT_MIN_SHARE 0.25f
#define FOLLOW_TRACK_QUIET_MS 20U
#define FOLLOW_TRACK_NEAR_RPM 40.0f
#define FOLLOW_TRACK_NEAR_MS 8U
#endif
