#ifndef FOLLOW_APP_H
#define FOLLOW_APP_H
#include "manual_pid.h"
#include "angle_follow.h"
#include "local_angle.h"
#include "imu_trace.h"
/* Independent, read-only diagnostics. No field is consumed by AF/MP/LA. */
typedef struct {
    uint8_t tx[60],incoming[60];
    uint8_t tx_part,tx_seq,tx_ready,rx_next,rx_seq,rx_active;
    uint8_t seen,state,error,healthy;
    uint16_t version;
    uint32_t boot,tx_tick,rx_start,received_tick,peer_boot,peer_uptime,rejected;
    HeadingFaultSnapshot fault;
} FollowDiagnostic;
typedef struct {
    Heading heading;
    AngleFollow follow;
    LocalAngle local;
    FollowDiagnostic diagnostic;
    uint8_t view,recalibrate,reset_link;
    float remote_friction_raw;
    uint32_t gyro_events;
    IMUTrace trace;
    IMUTraceRemote remote_trace;
    uint16_t trace_cursor;
    uint8_t rx_context[64],rx_context_locked;
    uint8_t dump_mode,dump_pending_status,dump_wait_seen;
    uint16_t dump_offset,dump_pending_length;
    uint32_t dump_wait_tick,dump_identity,dump_generation,dump_boot;
    uint8_t diag_pending,diag_pending_kind,diag_pending_payload[8];
    uint32_t diag_pending_tick,diag_pending_generation,diag_pending_boot,packet_run_session;
} FollowApp;
void FA_Init(FollowApp *a,MP_Control *c,uint32_t seed,uint32_t now);
/* 0=legacy command,1=handled,-1=rejected. No peripheral access here. */
int FA_Command(FollowApp *a,MP_Control *c,const char *s,uint32_t now);
void FA_Stop(FollowApp *a,MP_Control *c,uint8_t reason);
void FA_Step(FollowApp *a,MP_Control *c,uint32_t now,uint8_t key_down);
void FA_Telemetry(const FollowApp *a,const MP_Control *c,uint32_t now,float data[25]);
int FA_LinkEnabled(const FollowApp *a);
void FA_LinkReceive(FollowApp *a,MP_Control *c,const uint8_t data[8],uint32_t received,uint32_t now);
void FA_LinkFault(FollowApp *a,MP_Control *c);
/* Only matching actual TXOK completions advance diagnostic cursors. */
void FA_DiagnosticTxReset(FollowApp *a);
void FA_DiagnosticTxService(FollowApp *a,uint32_t now);
void FA_DiagnosticSubmitted(FollowApp *a,const uint8_t payload[8],uint8_t kind,uint32_t now);
uint8_t FA_DiagnosticCompleted(FollowApp *a,const uint8_t payload[8],uint8_t status,uint32_t now);
void FA_LinkPacket(FollowApp *a,uint32_t now,uint8_t out[8]);
void FA_PacketDiagnosticReset(FollowApp *a);
/* PG43@context1536,128B little endian, schema1:
 * 0magic,4schema/u8,5role,6valid,7actualflags,8now/u32,12h.tick,16age;
 * 20hstate/u8,21herr,22seen,23healthy,24AFstate,25zero_valid,26finite_yaw,
 * 27finite_rate,28relative_evaluated,29finite_relative,30over90,31expected_flags;
 * 32session/u32,36boot,40generation,44reason_bits(1state,2unseen,4yawNaN,
 * 8rateNaN,16age,32nozero,64AFstate,128relativeNaN,256over90,512mismatch);
 * 48yaw/f32,52rate,56zero,60relative(0 if unavailable),64limit/f32,68maxgap/u32;
 * 72seq_before/u8,73seq_after,74phase,75peerflags,76actualpacket[8];
 * 84fault_valid/u8,85fault_error,86fault_source,87Heading live branch;
 * 88rawtilt/f32,92estimatedtilt,96AFactual,100AFtarget,104peerage/u32,
 * 108diagnostic_dt,112diagnostic_flags,116run_tick,120kind/u8
 * (1 ACTIVE flags!=7;2 first business-fault withdrawal after same-session
 * ACTIVE,excluding AF_STOPPED/manual idle),121AFfault,122priorACTIVE,
 * 123..127reserved. valid0 means no qualifying observation, not proof of health.
 * FA_LinkPacket calls original AF_Packet once and never edits its output. */
int FA_DiagnosticPacket(FollowApp *a,uint32_t now,uint8_t data[8]);
void FA_DiagnosticSent(FollowApp *a);
void FA_TraceTelemetrySent(FollowApp *a);
void FA_ControlDiagnosticWrite(const FollowApp *a,const MP_Control *c,uint32_t now,uint8_t marker,uint8_t out[128]);
/* Pure stopped export framing; call Sent only after nonblocking UART accepts. */
int FA_DumpPacket(FollowApp *a,const MP_Control *c,uint32_t now,uint8_t out[296],uint16_t *length);
void FA_DumpSent(FollowApp *a,uint32_t now);
void FA_DiagnosticReceive(FollowApp *a,const uint8_t data[8],uint32_t received,uint32_t now);
#endif
