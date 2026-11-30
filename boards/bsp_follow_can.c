#include "bsp_follow_can.h"
#include "follow_config.h"
#include "can.h"
#include <string.h>
#define TX_DEADLINE_MS 5U
#define TX_MAX_AGE_MS 10U
#define DIAG_TX_MAX_MS 1U
/* Keep STOP/reboot packets in arrival order. Overflow invalidates the link. */
static struct {uint8_t data[8];uint32_t tick;} queue[32];
static volatile uint8_t head,tail,failed;
/* Diagnostics have independent bounded storage and may be discarded. */
static struct {uint8_t data[8];uint32_t tick;} diag_queue[16];
static volatile uint8_t diag_head,diag_tail;
static struct {uint8_t data[8],status;uint32_t tick;} diag_completion[8];
static uint8_t completion_head,completion_tail,completion_count;
static uint8_t initialized;
static FollowCAN_Stats stats;
static struct {
    uint8_t data[8],valid,moving;
    uint32_t born;
} waiting;
static struct {
    uint8_t data[8],moving,aborting,diag;
    uint32_t mailbox,born,submitted;
} flight;
static uint32_t last_attempt;
static uint8_t attempt_seen,active_watch;
static uint32_t active_since;
/* Fixed-size observers; their state is never consumed by the transport. */
#define CAP_EVENTS 64U
#define CAP_RX 1U
#define CAP_SUBMIT 2U
#define CAP_COMPLETE 3U
#define CAP_SUBMIT_ERROR 4U
#define CAP_QUEUED 5U
#define CAP_TRANSPORT 6U
static struct {
    uint8_t start[128],first[128],end[128],irq[64],events[CAP_EVENTS][16];
    uint32_t start_tick,freeze_tick,cause,total,services,max_tec,max_rec,max_depth,irqs,abnormal;
    uint32_t observed_tick;
    uint16_t head,count;
    uint8_t started,frozen,first_valid,irq_valid;
} capture;
static void cap32(uint8_t *p,uint32_t v) {
    unsigned i;for(i=0;i<4;i++)p[i]=(uint8_t)(v>>(8U*i));
}
static uint32_t cap_crc(const uint8_t *p,unsigned n) {
    uint32_t c=0xffffffffU;unsigned i;
    while(n--) {c^=*p++;for(i=0;i<8;i++)c=(c>>1)^((c&1U)?0xedb88320U:0U);}
    return ~c;
}
static void cap_snapshot(uint8_t out[128],uint32_t now,uint32_t cause) {
    uint32_t irq=__get_PRIMASK(),v[32];unsigned i;__disable_irq();
    v[0]=now;v[1]=hcan2.Instance->ESR;v[2]=hcan2.Instance->TSR;
    v[3]=hcan2.Instance->RF0R;v[4]=hcan2.Instance->MSR;v[5]=hcan2.Instance->MCR;
    v[6]=hcan2.Instance->IER;v[7]=hcan2.Instance->BTR;v[8]=hcan2.ErrorCode;
    v[9]=stats.rx;v[10]=stats.tx;v[11]=stats.busy;v[12]=stats.arbitration;
    v[13]=stats.tx_error;v[14]=stats.overflow;v[15]=stats.invalid;
    v[16]=(head-tail)&31U;v[17]=stats.peak;v[18]=failed;
    v[19]=flight.mailbox&&!flight.diag?(uint32_t)(now-flight.submitted):0U;
    v[20]=stats.last_error;v[21]=stats.diag_rx;v[22]=stats.diag_tx;
    v[23]=stats.diag_dropped;v[24]=stats.diag_error;
    v[25]=waiting.born;v[26]=flight.born;v[27]=flight.submitted;v[28]=flight.mailbox;
    v[29]=(uint32_t)initialized|((uint32_t)failed<<1)|((uint32_t)waiting.valid<<2)|
        ((uint32_t)waiting.moving<<3)|((uint32_t)flight.moving<<4)|
        ((uint32_t)flight.aborting<<5)|((uint32_t)flight.diag<<6)|((uint32_t)active_watch<<7);
    v[30]=active_since;v[31]=cause;
    __set_PRIMASK(irq);
    for(i=0;i<32;i++)cap32(out+4U*i,v[i]);
}
static int cap_esr_abnormal(uint32_t esr) {
    uint32_t lec=(esr>>4)&7U;
    return (esr&7U)||(lec>=1U&&lec<=6U);
}
static void cap_first(uint32_t now,uint32_t cause) {
    if(!capture.started||capture.frozen||capture.first_valid)return;
    /* Caller is main context. IRQs own only their separate pre-HAL snapshot. */
    cap_snapshot(capture.first,now,cause);capture.first_valid=1;
}
static void cap_event(uint32_t now,uint8_t kind,uint8_t result,uint32_t mailbox,const uint8_t data[8]) {
    uint8_t *p;uint32_t irq;
    if(!capture.started||capture.frozen)return;
    irq=__get_PRIMASK();__disable_irq();
    p=capture.events[capture.head];cap32(p,now);p[4]=kind;p[5]=result;
    p[6]=(uint8_t)mailbox;p[7]=(uint8_t)(mailbox>>8);
    if(data)memcpy(p+8,data,8);else memset(p+8,0,8);
    capture.head=(uint16_t)((capture.head+1U)%CAP_EVENTS);
    if(capture.count<CAP_EVENTS)capture.count++;capture.total++;
    __set_PRIMASK(irq);
}
void FollowCAN_CaptureStart(uint32_t now) {
    uint32_t irq=__get_PRIMASK();__disable_irq();
    memset(&capture,0,sizeof(capture));capture.start_tick=capture.observed_tick=now;
    capture.started=1;__set_PRIMASK(irq);cap_snapshot(capture.start,now,0);
}
void FollowCAN_CaptureService(uint32_t now) {
    uint32_t esr,depth,tec,rec;
    if(!capture.started||capture.frozen)return;
    capture.observed_tick=now;capture.services++;
    esr=hcan2.Instance->ESR;depth=(head-tail)&31U;
    tec=(esr>>16)&255U;rec=(esr>>24)&255U;
    if(tec>capture.max_tec)capture.max_tec=tec;
    if(rec>capture.max_rec)capture.max_rec=rec;
    if(depth>capture.max_depth)capture.max_depth=depth;
    /* LEC is a last observation, not a count and not proof of a new event.
     * Existing interrupt enables and register clearing policy stay unchanged. */
    if(cap_esr_abnormal(esr)||(hcan2.Instance->RF0R&0x10U)||
       (hcan2.ErrorCode&(HAL_CAN_ERROR_BOF|HAL_CAN_ERROR_RX_FOV0))) {
        capture.abnormal++;cap_first(now,0x100U);
    }
}
void FollowCAN_CaptureFreeze(uint32_t now,uint32_t cause) {
    uint32_t irq;
    if(!capture.started||capture.frozen)return;
    if(cause)cap_first(now,cause);
    cap_snapshot(capture.end,now,cause);
    irq=__get_PRIMASK();__disable_irq();
    capture.freeze_tick=now;capture.cause=cause;capture.frozen=1;
    __set_PRIMASK(irq);
}
void FollowCAN_PreIRQ(void) {
    uint32_t v[16],irq,i;
    if(!capture.started||capture.frozen)return;
    irq=__get_PRIMASK();__disable_irq();capture.irqs++;
    v[1]=hcan2.Instance->ESR;v[3]=hcan2.Instance->RF0R;
    if(!capture.irq_valid&&(cap_esr_abnormal(v[1])||(v[3]&0x10U)||(hcan2.Instance->MSR&4U))) {
        v[0]=HAL_GetTick();v[2]=hcan2.Instance->TSR;v[4]=hcan2.Instance->MSR;
        v[5]=hcan2.Instance->MCR;v[6]=hcan2.Instance->IER;v[7]=hcan2.Instance->BTR;
        v[8]=hcan2.ErrorCode;v[9]=(head-tail)&31U;v[10]=stats.rx;
        v[11]=stats.tx;v[12]=flight.mailbox;v[13]=waiting.valid;
        v[14]=failed;v[15]=0;
        for(i=0;i<16;i++)cap32(capture.irq+4U*i,v[i]);capture.irq_valid=1;
    }
    __set_PRIMASK(irq);
}
void FollowCAN_CaptureWrite(uint8_t out[1536],uint32_t now) {
    uint32_t irq;unsigned i,oldest;
    memset(out,0,FOLLOW_CAN_CAPTURE_BYTES);memcpy(out,"CD42",4);
    out[4]=1;out[5]=FOLLOW_ROLE;
    irq=__get_PRIMASK();__disable_irq();
    out[6]=(uint8_t)(capture.started|(capture.frozen<<1)|(capture.first_valid<<2)|(capture.irq_valid<<3));
    out[7]=CAP_EVENTS;cap32(out+8,capture.start_tick);cap32(out+12,capture.freeze_tick);
    cap32(out+16,capture.cause);cap32(out+20,capture.total);cap32(out+24,capture.count);
    cap32(out+28,now);memcpy(out+32,capture.start,128);memcpy(out+160,capture.first,128);
    memcpy(out+288,capture.end,128);memcpy(out+416,capture.irq,64);
    oldest=(capture.head+CAP_EVENTS-capture.count)%CAP_EVENTS;
    for(i=0;i<capture.count;i++)memcpy(out+480+16U*i,capture.events[(oldest+i)%CAP_EVENTS],16);
    cap32(out+1504,capture.services);cap32(out+1508,capture.max_tec);cap32(out+1512,capture.max_rec);
    cap32(out+1516,capture.max_depth);cap32(out+1520,capture.irqs);cap32(out+1524,capture.abnormal);
    cap32(out+1528,capture.total-capture.count);__set_PRIMASK(irq);
    cap32(out+1532,cap_crc(out,1532));
}
static void diag_complete(uint32_t now,uint32_t status) {
    uint8_t result;
    if(status&2U)result=FOLLOW_CAN_DIAG_TXOK;
    else if(flight.aborting)result=FOLLOW_CAN_DIAG_ABORTED;
    else if(status&(4U|8U))result=FOLLOW_CAN_DIAG_ERROR;
    else result=FOLLOW_CAN_DIAG_ABORTED;
    if(completion_count==8U) {
        completion_tail=(uint8_t)((completion_tail+1U)&7U);completion_count--;
        ++stats.diag_completion_dropped;
    }
    memcpy(diag_completion[completion_head].data,flight.data,8);
    diag_completion[completion_head].status=result;diag_completion[completion_head].tick=now;
    completion_head=(uint8_t)((completion_head+1U)&7U);completion_count++;
}
int FollowCAN_ReadDiagCompletion(uint8_t data[8],uint8_t *status,uint32_t *tick) {
    uint32_t irq=__get_PRIMASK();int found=0;__disable_irq();
    if(completion_count) {
        memcpy(data,diag_completion[completion_tail].data,8);
        *status=diag_completion[completion_tail].status;*tick=diag_completion[completion_tail].tick;
        completion_tail=(uint8_t)((completion_tail+1U)&7U);completion_count--;found=1;
    }
    __set_PRIMASK(irq);return found;
}
static uint8_t moving(const uint8_t data[8]) {
#if FOLLOW_ROLE == FOLLOW_ROLE_CHASSIS
    return (uint8_t)(data[1]!=0U);
#else
    return (uint8_t)((data[0]&6U)!=0U);
#endif
}
static uint32_t rqcp_flag(uint32_t mailbox) {
    return mailbox==CAN_TX_MAILBOX0?CAN_FLAG_RQCP0:
           mailbox==CAN_TX_MAILBOX1?CAN_FLAG_RQCP1:CAN_FLAG_RQCP2;
}
static uint32_t shift_for(uint32_t mailbox) {
    return mailbox==CAN_TX_MAILBOX0?0U:mailbox==CAN_TX_MAILBOX1?8U:16U;
}
/* TSR has write-one-to-clear completion bits. HAL's SET_BIT(TSR, ABRQ)
 * reads those bits back as ones and can erase an already completed request.
 * Only this module's registered mailbox may be cancelled. Do not cancel a
 * mailbox already empty; its completion must be retired by Service. */
static void abort_flight(void) {
    uint32_t shift;
    if(!flight.mailbox||flight.aborting)return;
    if(hcan2.Instance->TSR&(flight.mailbox<<26))return;
    shift=shift_for(flight.mailbox);
    WRITE_REG(hcan2.Instance->TSR,CAN_TSR_ABRQ0<<shift);
    flight.aborting=1;
}
static void fault(uint32_t now) {
    cap_first(now,0x200U);cap_event(now,CAP_TRANSPORT,0,flight.mailbox,0);
    failed=1;waiting.valid=0;
    if(flight.mailbox&&!flight.aborting) {
        abort_flight();
    }
}
static int configure(void) {
    CAN_FilterTypeDef f={0};uint32_t id=FOLLOW_ROLE==FOLLOW_ROLE_CHASSIS?FOLLOW_CAN_SAMPLE:FOLLOW_CAN_COMMAND;
    f.FilterActivation=ENABLE;f.FilterMode=CAN_FILTERMODE_IDMASK;
    f.FilterScale=CAN_FILTERSCALE_32BIT;f.FilterFIFOAssignment=CAN_RX_FIFO0;
    f.FilterBank=14;f.SlaveStartFilterBank=14;
    f.FilterIdHigh=id<<5;f.FilterMaskIdHigh=0x7ffU<<5;f.FilterMaskIdLow=6;
    if(HAL_CAN_ConfigFilter(&hcan2,&f)!=HAL_OK)return 0;
#if FOLLOW_ROLE == FOLLOW_ROLE_CHASSIS
    /* Exact standard DATA ID, separate from the peer-control filter. */
    f.FilterBank=15;f.FilterIdHigh=FOLLOW_CAN_DIAG<<5;
    if(HAL_CAN_ConfigFilter(&hcan2,&f)!=HAL_OK)return 0;
#endif
    return HAL_CAN_Start(&hcan2)==HAL_OK &&
        HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO0_MSG_PENDING|
            CAN_IT_RX_FIFO0_OVERRUN|CAN_IT_BUSOFF|CAN_IT_ERROR)==HAL_OK;
}
int FollowCAN_Init(void) {
    if(initialized)return FollowCAN_Healthy();
    initialized=(uint8_t)configure();
    if(!initialized)failed=1;
    return initialized;
}
int FollowCAN_Reset(void) {
    uint32_t irq;
    /* Explicit stopped recovery may use bounded HAL initialization. Normal
     * Service/Send never initializes hardware or waits for a mailbox. */
    FollowCAN_Abort();initialized=0;
    if(HAL_CAN_DeInit(&hcan2)!=HAL_OK) {failed=1;return 0;}
    /* Force CAN2's peripheral reset as well: MSP DeInit gates its APB clock,
     * so do not depend on a subsequent MCR write discarding old TX requests. */
    __HAL_RCC_CAN2_FORCE_RESET();__HAL_RCC_CAN2_RELEASE_RESET();
    if(HAL_CAN_Init(&hcan2)!=HAL_OK) {failed=1;return 0;}
    irq=__get_PRIMASK();__disable_irq();
    head=tail=diag_head=diag_tail=failed=0;
    completion_head=completion_tail=completion_count=0;
    memset(&waiting,0,sizeof(waiting));memset(&flight,0,sizeof(flight));
    attempt_seen=active_watch=0;
    __set_PRIMASK(irq);
    initialized=(uint8_t)configure();
    if(!initialized)failed=1;
    return initialized;
}
void FollowCAN_OnRx(CAN_HandleTypeDef *h) {
    CAN_RxHeaderTypeDef hdr;uint8_t data[8],next;
    uint32_t count,id=FOLLOW_ROLE==FOLLOW_ROLE_CHASSIS?FOLLOW_CAN_SAMPLE:FOLLOW_CAN_COMMAND;
    if(h->Instance!=CAN2)return;
    count=HAL_CAN_GetRxFifoFillLevel(h,CAN_RX_FIFO0);if(count>3U)count=3U;
    while(count--) {
        if(HAL_CAN_GetRxMessage(h,CAN_RX_FIFO0,&hdr,data)!=HAL_OK) {failed=1;break;}
#if FOLLOW_ROLE == FOLLOW_ROLE_CHASSIS
        if(hdr.StdId==FOLLOW_CAN_DIAG&&hdr.IDE==CAN_ID_STD&&hdr.RTR==CAN_RTR_DATA) {
            if(hdr.DLC!=8) {++stats.diag_dropped;continue;}
            ++stats.diag_rx;next=(uint8_t)((diag_head+1U)&15U);
            if(next==diag_tail) {++stats.diag_dropped;continue;}
            memcpy(diag_queue[diag_head].data,data,8);diag_queue[diag_head].tick=HAL_GetTick();
            __DMB();diag_head=next;continue;
        }
#endif
        if(hdr.IDE!=CAN_ID_STD||hdr.RTR!=CAN_RTR_DATA||hdr.DLC!=8||hdr.StdId!=id) {
            ++stats.invalid;continue;
        }
        ++stats.rx;
        next=(uint8_t)((head+1U)&31U);
        if(next==tail) {failed=1;++stats.overflow;cap_event(capture.observed_tick,CAP_RX,2,0,data);continue;}
        memcpy(queue[head].data,data,8);queue[head].tick=HAL_GetTick();
        cap_event(queue[head].tick,CAP_RX,1,0,data);
        __DMB();head=next;
        if(((head-tail)&31U)>stats.peak)stats.peak=(head-tail)&31U;
    }
}
int FollowCAN_Read(uint8_t data[8],uint32_t *tick) {
    uint32_t irq=__get_PRIMASK();int found=0;__disable_irq();
    if(tail!=head) {
        memcpy(data,queue[tail].data,8);*tick=queue[tail].tick;
        tail=(uint8_t)((tail+1U)&31U);found=1;
    }
    __set_PRIMASK(irq);return found;
}
int FollowCAN_ReadDiag(uint8_t data[8],uint32_t *tick) {
    uint32_t irq=__get_PRIMASK();int found=0;__disable_irq();
    if(diag_tail!=diag_head) {
        memcpy(data,diag_queue[diag_tail].data,8);*tick=diag_queue[diag_tail].tick;
        diag_tail=(uint8_t)((diag_tail+1U)&15U);found=1;
    }
    __set_PRIMASK(irq);return found;
}
int FollowCAN_Healthy(void) {
    if(hcan2.ErrorCode&(HAL_CAN_ERROR_BOF|HAL_CAN_ERROR_RX_FOV0))failed=1;
    return initialized&&!failed;
}
void FollowCAN_Abort(void) {
    waiting.valid=0;active_watch=0;
    if(flight.mailbox&&!flight.aborting) {
        abort_flight();
    }
}
void FollowCAN_Service(uint32_t now) {
    CAN_TxHeaderTypeDef h={0};uint32_t status,mailbox,tsr;
    stats.last_error=hcan2.ErrorCode;
    /* TX notifications are disabled: this sole owner polls/clears only its own
     * mailbox's result before it can be reused, even across RX/error IRQs. */
    if(flight.mailbox) {
        tsr=hcan2.Instance->TSR;status=(tsr>>shift_for(flight.mailbox))&15U;
        if(status&1U) {
            uint8_t retry=0;
            if(!flight.diag)cap_event(now,CAP_COMPLETE,(uint8_t)status,flight.mailbox,flight.data);
            __HAL_CAN_CLEAR_FLAG(&hcan2,rqcp_flag(flight.mailbox));
            if(flight.diag) {
                diag_complete(now,status);
                if(status&2U)++stats.diag_tx;
                else if(status&(4U|8U))++stats.diag_error;
            } else if(status&2U) {++stats.tx;if(flight.moving)active_since=now;}
            else if(status&4U) {++stats.arbitration;retry=1;}
            else if(status&8U) {++stats.tx_error;retry=1;}
            if(retry&&!flight.aborting&&flight.moving) {
                if((uint32_t)(now-flight.born)>=TX_DEADLINE_MS)fault(now);
                else if(!waiting.valid) {
                    memcpy(waiting.data,flight.data,8);waiting.born=flight.born;
                    waiting.moving=flight.moving;waiting.valid=1;
                }
            }
            flight.mailbox=0;flight.aborting=0;
        } else if(tsr&(flight.mailbox<<26)) {
            /* Empty without RQCP gives no proof of TXOK (e.g. late abort).
             * Release bookkeeping without inventing a successful delivery.
             * A moving request without an explicit cancellation faults: clearing
             * flight must never forgive its existing transmission deadline. */
            uint8_t uncertain_moving=(uint8_t)(!flight.diag&&flight.moving&&!flight.aborting);
            if(flight.diag) {diag_complete(now,0);++stats.diag_error;}
            else {++stats.tx_error;cap_event(now,CAP_COMPLETE,0,flight.mailbox,flight.data);}
            flight.mailbox=0;flight.aborting=0;
            if(uncertain_moving)fault(now);
        } else if(flight.diag&&(uint32_t)(now-flight.submitted)>=DIAG_TX_MAX_MS) {
            if(!flight.aborting) {
                ++stats.diag_dropped;
                abort_flight();
            }
        } else if(!flight.diag&&(uint32_t)(now-flight.submitted)>=TX_DEADLINE_MS) {
            ++stats.busy;
            if(flight.moving)fault(now);
            else if(!flight.aborting) {
                abort_flight();
            }
        }
    }
    if(!FollowCAN_Healthy()) {fault(now);return;}
    /* This age belongs to the continuous outstanding-work episode, not the
     * latest payload. Coalescing newer values cannot conceal five ms without
     * a successful active transmission. Gaps with no work do not count. */
    if(!(waiting.valid&&waiting.moving)&&!(flight.mailbox&&flight.moving))active_watch=0;
    if(active_watch&&(uint32_t)(now-active_since)>=TX_DEADLINE_MS) {fault(now);return;}
    if(!waiting.valid)return;
    if((uint32_t)(now-waiting.born)>=TX_MAX_AGE_MS) {
        if(waiting.moving)fault(now);else waiting.valid=0;
        return;
    }
    if(flight.mailbox||HAL_CAN_GetTxMailboxesFreeLevel(&hcan2)==0U) {
        ++stats.busy;
        if(waiting.moving&&(uint32_t)(now-waiting.born)>=TX_DEADLINE_MS)fault(now);
        return;
    }
    /* Retry active-session failures at most once/ms. Idle discovery errors are
     * discarded until the next 10 ms packet: no absent-peer ACK-error storm. */
    if(attempt_seen&&(uint32_t)(now-last_attempt)<1U)return;
    h.StdId=FOLLOW_ROLE==FOLLOW_ROLE_CHASSIS?FOLLOW_CAN_COMMAND:FOLLOW_CAN_SAMPLE;
    h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=8;
    last_attempt=now;attempt_seen=1;
    if(HAL_CAN_AddTxMessage(&hcan2,&h,waiting.data,&mailbox)!=HAL_OK) {
        ++stats.tx_error;cap_event(now,CAP_SUBMIT_ERROR,1,0,waiting.data);
        if(waiting.moving) {
            if((uint32_t)(now-waiting.born)>=TX_DEADLINE_MS)fault(now);
        } else waiting.valid=0;
        return;
    }
    cap_event(now,CAP_SUBMIT,0,mailbox,waiting.data);
    flight.mailbox=mailbox;flight.born=waiting.born;flight.submitted=now;
    flight.moving=waiting.moving;flight.aborting=flight.diag=0;memcpy(flight.data,waiting.data,8);
    waiting.valid=0;
}
int FollowCAN_Send(const uint8_t data[8]) {
    uint32_t now=HAL_GetTick();uint8_t active=moving(data);
    cap_event(now,CAP_QUEUED,active,0,data);
    if(!FollowCAN_Healthy())return 0;
    /* A pending STOP/withdrawal stays until submitted. A later handshake retry
     * supplies ALIGN/RUN after STOP; it cannot replace the pending STOP. */
    if(waiting.valid&&!waiting.moving&&active) {++stats.busy;return 1;}
    if(active&&!active_watch) {active_watch=1;active_since=now;}
    if(!active)active_watch=0;
    /* Publish withdrawal before Service can submit any older queued RUN. */
    memcpy(waiting.data,data,8);waiting.born=now;waiting.moving=active;waiting.valid=1;
    if(flight.mailbox&&(flight.diag||(!active&&flight.moving))&&!flight.aborting) {
        if(flight.diag)++stats.diag_dropped;
        abort_flight();
    }
    FollowCAN_Service(now);return FollowCAN_Healthy();
}
int FollowCAN_SendDiag(const uint8_t data[8]) {
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
    CAN_TxHeaderTypeDef h={0};uint32_t now=HAL_GetTick(),mailbox;
    /* Retire any completion and give already queued control first priority. */
    FollowCAN_Service(now);
    if(!FollowCAN_Healthy()||waiting.valid||flight.mailbox||
       HAL_CAN_GetTxMailboxesFreeLevel(&hcan2)==0U)return 0;
    if(attempt_seen&&(uint32_t)(now-last_attempt)<1U)return 0;
    h.StdId=FOLLOW_CAN_DIAG;h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=8;
    last_attempt=now;attempt_seen=1;
    if(HAL_CAN_AddTxMessage(&hcan2,&h,(uint8_t*)data,&mailbox)!=HAL_OK) {
        ++stats.diag_error;return 0;
    }
    flight.mailbox=mailbox;flight.born=flight.submitted=now;
    flight.moving=flight.aborting=0;flight.diag=1;memcpy(flight.data,data,8);
    return 1;
#else
    (void)data;return 0;
#endif
}
void FollowCAN_GetStats(FollowCAN_Stats *out) {
    uint32_t irq=__get_PRIMASK();__disable_irq();
    *out=stats;out->depth=(head-tail)&31U;out->failed=failed;
    out->tx_age=flight.mailbox&&!flight.diag?(uint32_t)(HAL_GetTick()-flight.submitted):0U;
    __set_PRIMASK(irq);
}
