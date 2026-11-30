#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H
#include "main.h"
#include "manual_pid.h"
void Motor_ReadFeedback(MP_Feedback out[4]);
HAL_StatusTypeDef Motor_SendCurrents(const int16_t current[4]);
void Motor_AbortPending(void);
/* Read-only 128-byte MR42/v1 mirror; no initialization or motor CAN writes. */
void Motor_DiagnosticRawWrite(uint8_t out[128],uint32_t now);
#endif
