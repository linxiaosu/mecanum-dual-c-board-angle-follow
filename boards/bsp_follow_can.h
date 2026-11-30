#ifndef BSP_FOLLOW_CAN_H
#define BSP_FOLLOW_CAN_H
#include "main.h"
typedef struct {
    uint32_t rx,tx,busy,arbitration,tx_error,overflow,invalid;
    uint32_t depth,peak,failed,tx_age,last_error;
    /* Diagnostic traffic is isolated from the legacy control counters. */
    uint32_t diag_rx,diag_tx,diag_dropped,diag_error;
    uint32_t diag_completion_dropped;
} FollowCAN_Stats;
int FollowCAN_Init(void);
/* Called only with motion stopped. Reinitializes CAN2, never CAN1 or a motor. */
int FollowCAN_Reset(void);
void FollowCAN_OnRx(CAN_HandleTypeDef *h);
int FollowCAN_Read(uint8_t data[8],uint32_t *tick);
int FollowCAN_Send(const uint8_t data[8]);
/* Chassis-only RX; diagnostic overflow drops data, never faults control. */
int FollowCAN_ReadDiag(uint8_t data[8],uint32_t *tick);
/* Handheld-only, best effort. 1 = submitted, 0 = busy/unavailable.
 * Never queues behind control, retries, renews control freshness or arms. */
int FollowCAN_SendDiag(const uint8_t data[8]);
enum {FOLLOW_CAN_DIAG_TXOK=1,FOLLOW_CAN_DIAG_ABORTED=2,FOLLOW_CAN_DIAG_ERROR=3};
/* Exactly one bounded notification per retired submitted diagnostic. Submit is
 * not TXOK. Payload must match the application pending fragment before advance.
 * HAL submit failure returns 0, emits no completion. Reset clears notifications. */
int FollowCAN_ReadDiagCompletion(uint8_t data[8],uint8_t *status,uint32_t *tick);
/* Busy accepts/coalesces data; only an unhealthy transport rejects Send. */
void FollowCAN_Service(uint32_t now);
void FollowCAN_GetStats(FollowCAN_Stats *out);
int FollowCAN_Healthy(void);
void FollowCAN_Abort(void);
/* Read-only diagnostics. No CAN register writes, HAL transport calls or recovery.
 * Start resets this run only; Freeze cause 0 is normal, nonzero is a fault.
 * CaptureWrite serializes exactly 1536 bytes (CD42/v1), including CRC32. */
#define FOLLOW_CAN_CAPTURE_BYTES 1536U
void FollowCAN_CaptureStart(uint32_t now);
void FollowCAN_CaptureService(uint32_t now);
void FollowCAN_CaptureFreeze(uint32_t now,uint32_t cause);
void FollowCAN_PreIRQ(void);
void FollowCAN_CaptureWrite(uint8_t out[1536],uint32_t now);
#endif
