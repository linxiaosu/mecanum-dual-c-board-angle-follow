#ifndef HEADING_H
#define HEADING_H
#include <stdint.h>

/* First-stage LEVEL-ONLY relative yaw, not an attitude EKF.
 * Board component side up; clockwise viewed from above is positive.
 * Moving/tilting during calibration restarts the static window. */
#define HEADING_CAL_MS 3000U
#define HEADING_WARM_MS 1000U
#define HEADING_MAX_GAP_MS 10U
/* Population variance M2/N, in (deg/s)^2; unchanged from 1028. */
#define HEADING_CAL_VARIANCE_MAX 0.04f
/* Handheld fusion and chassis READY transient qualification.
 * These guards do not change the tilt limits or the stationary calibration. */
#define HEADING_TILT_LIMIT_DEG 15.0f
#define HEADING_TILT_RAW_HARD_DEG 150.0f
#define HEADING_TILT_RAW_HOLD_MS 200U
#define HEADING_CHASSIS_TILT_HOLD_MS 12U
#define HEADING_CHASSIS_TILT_HARD_DEG 150.0f
#define HEADING_TILT_CORRECTION_MS 500.0f
#define HEADING_TILT_CORRECTION_DPS 10.0f
#define HEADING_TILT_TRUST_MIN 8.5f
#define HEADING_TILT_TRUST_MAX 11.0f
#define HEADING_TILT_INNOVATION_DEG 30.0f

/* READY range qualification uses consecutive fresh observations. Handheld Z
 * uses only the hard gyro limit; handheld X/Y and all chassis axes also use
 * the soft hold. Calibration retains immediate 450deg/s on every axis. */
#define HEADING_ACCEL_RANGE_HOLD_MS 20U
#define HEADING_ACCEL_NORM_SQ_MIN   41.0f
#define HEADING_ACCEL_NORM_SQ_MAX   177.0f
#define HEADING_ACCEL_NORM_HARD     50.0f
#define HEADING_GYRO_SOFT_DPS       450.0f
#define HEADING_GYRO_HARD_DPS       700.0f
#define HEADING_GYRO_RANGE_HOLD_MS  20U


enum { HEADING_CALIBRATING=0, HEADING_READY=1, HEADING_ERROR=2 };
enum { HEADING_OK=0, HEADING_IO=1, HEADING_TIMING=2,
       HEADING_TILT=3, HEADING_RANGE=4, HEADING_TEMPERATURE=5 };
enum { HC_NONE=0,HC_ACCEL=1,HC_TILT=2,HC_GAP=3,HC_MOTION=4,HC_VARIANCE=5 };
typedef struct {
    float gyro[3],accel[3],temperature;
} HeadingSample;
/* Latched BEFORE a variance-rejected window is cleared. X=1,Y=2,Z=4. */
typedef struct {
    float variance[3];
    uint32_t samples,ms,tick;
    uint8_t axis_mask;
} HeadingRejectedWindow;
/* First IMU failure since successful Heading_Init. Raw data is copied BEFORE
 * later samples can overwrite it. Source: 1=failing sample, 2=last cached
 * sample (IO/freshness failure), 3=no sample yet. Valid: 0=none, 1=present,
 * 2=present with non-finite/uncomputable fields (telemetry uses placeholders).
 * tick is the failure time, not the acquisition time of a cached sample. */
typedef struct {
    HeadingSample raw;
    float accel_norm,tilt_deg;
    uint32_t tick;
    uint8_t valid,error,source;
} HeadingFaultSnapshot;
/* 1042 observation only. Branches describe the ORIGINAL decision which failed.
 * They never select, relax or retry a control/health decision. */
enum {
    HDB_NONE=0,HDB_IO=1,HDB_TIMING_FRESH=2,HDB_TIMING_SAMPLE_GAP=3,
    HDB_TILT_CHASSIS_RAW=4,HDB_TILT_PREDICTED=5,HDB_TILT_RAW_HARD=6,
    HDB_TILT_RAW_HOLD=7,HDB_TILT_CORRECTED=8,
    HDB_RANGE_GYRO_NONFINITE=9,HDB_RANGE_ACCEL_NONFINITE=10,
    HDB_RANGE_GYRO_X=11,HDB_RANGE_GYRO_Y=12,HDB_RANGE_GYRO_Z=13,
    HDB_RANGE_NORM_LOW=14,HDB_RANGE_NORM_HIGH=15,
    HDB_EST_GRAVITY=16,HDB_EST_TILT=17,HDB_EST_BIAS=18,HDB_EST_RATE=19,
    HDB_EST_PREDICT_NORMALIZE=20,HDB_EST_CORRECT_NORMALIZE=21,
    HDB_EST_CORRECT_TILT=22,HDB_EST_SEED=23,
    HDB_TEMP_NONFINITE=24,HDB_TEMP_LOW=25,HDB_TEMP_HIGH=26,HDB_TEMP_DRIFT=27,
    HDB_RANGE_OTHER=28,HDB_TEMP_OTHER=29,HDB_TIMING_OTHER=30,
    HDB_TILT_CHASSIS_HOLD=31,HDB_TILT_CHASSIS_HARD=32,
    HDB_RANGE_GYRO_HOLD_X=33,HDB_RANGE_GYRO_HOLD_Y=34,HDB_RANGE_GYRO_HOLD_Z=35
};
enum {
    HDF_SAMPLE=1U,HDF_NORM_VALID=2U,HDF_RAW_TILT_VALID=4U,
    HDF_PREDICTED_VALID=8U,HDF_CORRECTED_VALID=16U,HDF_INNOVATION_VALID=32U,
    HDF_CORRECTION_ALLOWED=64U,HDF_CORRECTION_USED=128U,
    HDF_NORM_REJECTED=256U,HDF_INNOVATION_REJECTED=512U,
    HDF_RAW_PENDING=1024U,HDF_GRAVITY_VALID=2048U,
    HDF_CACHED_SOURCE=4096U,HDF_NO_SAMPLE_SOURCE=8192U,HDF_DT_ZERO=16384U,
    HDF_FIRST_VALID=32768U
};
/* sample_tick is the latest Heading_Update input time, not a hardware timestamp.
 * last_good_tick keeps the legacy h->tick and may predate a failing input.
 * accel_norm_sq avoids adding a square-root to the control path. Unavailable
 * quantities are zero and MUST be interpreted with flags; zero is not evidence.
 * CORRECTION_ALLOWED means the dt/norm gate passed; INNOVATION_REJECTED
 * may still block it. CORRECTION_USED means the original correction was entered.
 * first is copied only at the legacy first-fault latch, before ERROR/rate=0. */
typedef struct {
    uint32_t tick,sample_tick,sample_number,dt_ms,raw_pending_ms,flags;
    uint16_t branch;
    uint8_t error,source,state,axis;
    float accel_norm_sq,raw_tilt_deg,predicted_tilt_deg,corrected_tilt_deg,innovation_deg;
    float gravity[3],bias[3],temperature,cal_temperature,yaw,rate;
    uint32_t raw_tilt_since,last_good_tick,cal_ms,total_samples;
} HeadingDiagnostic;
#define HEADING_DIAGNOSTIC_BYTES 256U
#define HEADING_DIAGNOSTIC_RECORD_BYTES 112U
typedef struct {
    float yaw,rate,bias[3],temperature,tilt_deg;
    float mean[3],m2[3],cal_temperature;
    uint32_t tick,start_tick,cal_ms,samples;
    uint8_t state,error,seen;
    HeadingSample raw;
    uint32_t resets,total_samples;
    uint8_t reset_reason;
    uint32_t variance_rejects;
    HeadingRejectedWindow rejected;
    HeadingFaultSnapshot fault;
    /* Body-frame unit gravity. Seed ONLY on successful stationary calibration.
     * tilt_deg/fault.tilt_deg keep their original RAW telemetry meanings.
     * These extra estimator fields are not in the unchanged CAN diagnostic block. */
    float gravity[3],estimated_tilt_deg;
    uint32_t raw_tilt_since;
    uint8_t gravity_valid,raw_tilt_pending;
		uint32_t accel_range_since;
		uint8_t accel_range_pending;
    /* Any-axis OR candidate: changing axis/sign does not restart the dwell.
     * A separate flag makes a candidate starting at tick zero unambiguous. */
    uint32_t gyro_range_since;
    uint8_t gyro_range_pending;
    HeadingDiagnostic diagnostic_live,diagnostic_first;
} Heading;
/* Read-only view of the existing Welford window. Empty window => zeros.
 * The returned mask uses the SAME strict >0.04 decision as calibration. */
uint8_t Heading_WindowVariance(const Heading *h,float variance[3]);
float Heading_Wrap(float deg);
void Heading_Init(Heading *h,uint32_t now);
void Heading_Fail(Heading *h,uint8_t error,uint32_t now);
void Heading_Update(Heading *h,const HeadingSample *sample,uint32_t now);
int Heading_Healthy(const Heading *h,uint32_t now);
void Heading_CheckFresh(Heading *h,uint32_t now);
/* Pure little-endian serialization; no sensor/CAN access and no state changes.
 * 0..3 HD42; 4 schema=1; 5 role; 6 legacy first valid (0/1/2); 7 record=112;
 * 8 u16 length=256; 10 u16 reserved; 12 u32 capabilities=1.
 * 16 live record, 128 first record. Each record:
 * 0 tick/u32,4 sample_tick,8 sample_number,12 dt,16 raw_pending_ms,20 flags;
 * 24 branch/u16,26 error/u8,27 source/u8,28 state/u8,29 axis/u8,30 reserved/u16;
 * 32 norm_squared/f32,36 raw_tilt,40 predicted_tilt,44 corrected_tilt,
 * 48 innovation_deg,52 gravity[3],64 bias[3],76 temperature,80 cal_temperature,
 * 84 yaw,88 rate,92 raw_tilt_since/u32,96 last_good_tick,100 cal_ms,
 * 104 total_samples,108 reserved/u32.
 * 240..255 f32 thresholds: norm_sq_min=41,max=177,gyro_hard=550,temp_drift=8.
 * READY gyro soft450/10ms is identified by branch33..35; calibration keeps
 * immediate450 (branch11..13). No wire fields are added for the candidate.
 * Floats preserve IEEE-754 bit patterns including NaN/Inf; flags define validity.
 * source: 1 current input,2 cached input,3 no input; axis 1/2/3 or 0 none. */
void Heading_DiagnosticWrite(const Heading *h,uint8_t out[HEADING_DIAGNOSTIC_BYTES]);
#endif
