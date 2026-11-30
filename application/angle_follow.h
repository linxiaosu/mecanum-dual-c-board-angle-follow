#ifndef ANGLE_FOLLOW_H
#define ANGLE_FOLLOW_H
#include "heading.h"
#include "follow_config.h"
enum { AF_IDLE=0,AF_ALIGN=1,AF_WAIT_RUN=2,AF_ACTIVE=3,AF_FAULT=4,AF_STOP_SYNC=5 };
enum { AF_NO_FAULT=0,AF_IMU=1,AF_LINK=2,AF_SESSION=3,AF_ALIGN_TIMEOUT=4,
       AF_MOVED=5,AF_BUS=6,AF_MOTOR=7,AF_STOPPED=8,
       AF_RUN_TIMEOUT=12,AF_LIMIT=13,AF_JUMP=14 };
enum { AF_DRY=0,AF_SINGLE=1,AF_ALL=2 };
enum { AF_CMD_STOP=0,AF_CMD_ALIGN=1,AF_CMD_RUN=2 };
enum { AF_SMOOTH_OFF=0,AF_SMOOTH_IDLE=1,AF_SMOOTH_ACCEL=2,
       AF_SMOOTH_TRACK=3,AF_SMOOTH_DECEL=4,AF_SMOOTH_REVERSE=5,
       AF_SMOOTH_FINISH=6,AF_SMOOTH_SETTLED=7 };
typedef struct {
    float accel,decel,jerk,response,lookahead_s,finish_s;
} AF_SmoothParameters;
typedef struct {
    uint8_t role,state,fault,stage,settled,peer_seen,peer_seq,tx_seq;
    uint8_t peer_flags,command_phase,command_seen,zero_valid,tracking_valid;
    float kp,kd,tolerance,exit_tolerance,zero,target,actual,error,rpm;
    uint32_t session,seed,peer_tick,start_tick,peer_session,run_tick;
    uint32_t rejected,duplicates,stale,session_rejected;
    float tracked_yaw;
    uint32_t tracked_tick;
    uint8_t smooth_enabled,smooth_phase,smooth_seen,smooth_finishing,smooth_reversing;
    uint8_t smooth_reverse_ramp;
    int8_t smooth_direction;
    float raw_rpm,smooth_rpm,smooth_accel,normal_output_scale;
    uint32_t smooth_tick,smooth_dt_ms;
    AF_SmoothParameters smooth_parameters;
    /* 1048 receiver-side target-rate estimate; not a raw gyro CAN channel.
     * This path is selected explicitly by AF_Step, never by LOCAL. */
    uint8_t track_control_active,track_brake,track_feedback_valid;
    uint8_t track_source_seen,track_rate_valid,track_near_seen,track_quiet_seen;
    int8_t track_intent_dir,track_brake_origin;
    uint32_t track_source_tick,track_rate_tick,track_quiet_tick,track_near_tick;
    float track_source_angle,track_target_rate,track_feedforward_rpm;
    float track_feedback_mean,track_feedback_max;
} AngleFollow;
void AF_Init(AngleFollow *f,uint8_t role,uint32_t seed);
void AF_Stop(AngleFollow *f,uint8_t fault);
int AF_Start(AngleFollow *f,const Heading *h,uint32_t now);
void AF_Receive(AngleFollow *f,const Heading *h,const uint8_t data[8],uint32_t now);
void AF_ReceiveAt(AngleFollow *f,const Heading *h,const uint8_t data[8],uint32_t received,uint32_t now);
int AF_Busy(const AngleFollow *f);
uint32_t AF_RunRemaining(const AngleFollow *f,uint32_t now);
void AF_Step(AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed);
/* Shared clockwise-positive angle outer loop; inputs actual/error are prepared
 * by the selected target source. Output rpm is converted to raw motor signs
 * by the application, exactly once. */
void AF_Control(AngleFollow *f,const Heading *h,uint16_t speed);
void AF_ControlAt(AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed);
void AF_TrackControlAt(AngleFollow *f,const Heading *h,uint32_t now,uint16_t speed);
void AF_TrackObserveFeedback(AngleFollow *f,float mean_rpm,float max_abs_rpm,uint8_t valid);
/* Clears motion history without changing the parked opt-in setting. */
void AF_ResetMotion(AngleFollow *f);
int AF_SmoothParametersValid(const AF_SmoothParameters *p);
void AF_Packet(AngleFollow *f,const Heading *h,uint32_t now,uint8_t out[8]);
uint32_t AF_PeerAge(const AngleFollow *f,uint32_t now);
/* Project the current sample from adjacent wrapped headings. The relative
 * position itself is not wrapped, so crossing +/-180 cannot re-enter range. */
float AF_Relative(const AngleFollow *f,const Heading *h);
#endif
