#include "bsp_can.h"
#include "main.h"
#include "can.h"
void can_filter_init(void) {
    CAN_FilterTypeDef f={0};
    f.FilterActivation=ENABLE; f.FilterMode=CAN_FILTERMODE_IDMASK;
    f.FilterScale=CAN_FILTERSCALE_32BIT; f.FilterFIFOAssignment=CAN_RX_FIFO0;
    f.FilterBank=0; f.SlaveStartFilterBank=14;
    f.FilterIdHigh=(0x200U<<5); f.FilterMaskIdHigh=(0x7f8U<<5);
    f.FilterMaskIdLow=6; /* standard DATA only */
    if(HAL_CAN_ConfigFilter(&hcan1,&f)!=HAL_OK || HAL_CAN_Start(&hcan1)!=HAL_OK ||
       HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING)!=HAL_OK) Error_Handler();
}
