#include "CAN_receive.h"
#include "can.h"
#include "bsp_follow_can.h"
#include "follow_config.h"
#include <string.h>
static volatile MP_Feedback feedback[4];
static uint8_t diagnostic_raw[4][8];
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h) {
    CAN_RxHeaderTypeDef hdr; uint8_t data[8]; unsigned i;
    if(h->Instance!=CAN1) {FollowCAN_OnRx(h);return;}
    while(HAL_CAN_GetRxFifoFillLevel(h,CAN_RX_FIFO0)) {
        if(HAL_CAN_GetRxMessage(h,CAN_RX_FIFO0,&hdr,data)!=HAL_OK) break;
        if(hdr.IDE!=CAN_ID_STD||hdr.RTR!=CAN_RTR_DATA||hdr.DLC!=8||hdr.StdId<0x201||hdr.StdId>0x204) continue;
        i=hdr.StdId-0x201;
        feedback[i].cycles=DWT->CYCCNT;
        feedback[i].encoder=(uint16_t)((uint16_t)data[0]<<8|data[1]);
        feedback[i].rpm=(int16_t)((uint16_t)data[2]<<8|data[3]);
        feedback[i].tick=HAL_GetTick(); feedback[i].seen=1;
        ++feedback[i].sequence;
        memcpy(diagnostic_raw[i],data,8);
    }
}
void Motor_ReadFeedback(MP_Feedback out[4]) {
    unsigned i; uint32_t irq=__get_PRIMASK(); __disable_irq();
    for(i=0;i<4;i++) out[i]=feedback[i];
    __set_PRIMASK(irq);
}
void Motor_AbortPending(void) {
    HAL_CAN_AbortTxRequest(&hcan1,CAN_TX_MAILBOX0|CAN_TX_MAILBOX1|CAN_TX_MAILBOX2);
}
HAL_StatusTypeDef Motor_SendCurrents(const int16_t current[4]) {
    CAN_TxHeaderTypeDef hdr={0}; uint8_t data[8]; uint32_t mailbox; unsigned i;
    hdr.StdId=0x200; hdr.IDE=CAN_ID_STD; hdr.RTR=CAN_RTR_DATA; hdr.DLC=8;
    for(i=0;i<4;i++) {uint16_t raw=(uint16_t)current[i]; data[i*2]=(uint8_t)(raw>>8); data[i*2+1]=(uint8_t)raw;}
    return HAL_CAN_AddTxMessage(&hcan1,&hdr,data,&mailbox);
}

static void motor_diag32(uint8_t *p,uint32_t v) {
    unsigned i;for(i=0;i<4;i++)p[i]=(uint8_t)(v>>(8U*i));
}
void Motor_DiagnosticRawWrite(uint8_t out[128],uint32_t now) {
    uint32_t irq=__get_PRIMASK();unsigned i;
    memset(out,0,128);memcpy(out,"MR42",4);out[4]=1;out[5]=FOLLOW_ROLE;
    motor_diag32(out+8,now);__disable_irq();
    for(i=0;i<4;i++) {
        uint8_t *p=out+32U+24U*i;
        if(feedback[i].seen)out[6]|=(uint8_t)(1U<<i);
        memcpy(p,diagnostic_raw[i],8);motor_diag32(p+8,feedback[i].tick);
        motor_diag32(p+12,feedback[i].cycles);motor_diag32(p+16,feedback[i].sequence);
        motor_diag32(p+20,feedback[i].seen?(uint32_t)(now-feedback[i].tick):0xffffffffU);
    }
    __set_PRIMASK(irq);
}
