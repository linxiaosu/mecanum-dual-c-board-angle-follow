/* 1036: read-only remote IMU diagnostics; control/IMU protection unchanged.
 * Follow_Chassis/Follow_Handheld are distinct compile-time roles.
 * IMU/CAN2 failure does not change legacy keyboard control. Follow is opt-in.
 * Boot: stopped in KEY mode. SPEED=0..4000 sets the magnitude.
 * KEY=W/S/A/D/Q/E starts leased motion; KEY=0 stops; renew within 500 ms.
 * MODE=ALL restores direct SPEED control. MOVE=W/S/A/D/Q/E selects direction.
 * WHEEL=1..4 selects gains/telemetry only. No automatic gain tuning.
 * SINGLE=n remains available only for explicit one-ESC diagnostics.
 * C-board connector UART2 = MCU USART1, PA9 TX / PB7 RX, 9600 8N1.
 * C620 IDs 1/2/3/4 = front-left/front-right/rear-left/rear-right, CAN1.
 */
#include "main.h"
#include "can.h"
#include "gpio.h"
#include "usart.h"
#include "bsp_can.h"
#include "CAN_receive.h"
#include "manual_pid.h"
#include "follow_app.h"
#include "bsp_heading.h"
#include "bsp_follow_can.h"
#include <string.h>
#include <math.h>
static MP_Control control;
static FollowApp follow_app;
static uint8_t rx_byte;
static volatile uint8_t rx_error;
static volatile uint16_t rx_head,rx_tail;
static uint8_t rx_ring[256];
static char line[64];
static unsigned line_length;
static uint8_t discard_line;
static uint32_t line_tick;
static struct { float data[MP_TELEMETRY_CHANNELS]; uint8_t tail[4]; } telemetry;
void SystemClock_Config(void);
static uint8_t dump_packet[296],boot_diagnostic[128],entry_control[128];
static uint32_t boot_reset_csr,capture_generation;
static struct {
    uint32_t loops,steps,polls,max_gap_cycles,max_duration_cycles,max_control_gap,max_imu_gap;
    uint32_t last_entry_cycles,previous_control,previous_imu;
} loop_diagnostic;
static struct {
    uint32_t rx_bytes,ring_overflow,rx_error_callback,rearm_failed,recoveries,line_timeouts,line_invalid;
    uint32_t tx_failed,tx_packets,tx_dump,tx_legacy,max_ring_depth;
} uart_diagnostic;
static struct {
    uint32_t polls,new_samples,no_sample,io_fail,max_gap,last_tick,first_tick;
    float norm_min,norm_max,temp_min,temp_max,amin[3],amax[3],gmin[3],gmax[3];
    HeadingSample last;
    uint8_t seen;
} whole_imu;
static uint8_t capture_trigger_seen;
static void boot_diagnostic_init(void) {
    uint8_t *p=boot_diagnostic;
    memset(p,0,128);memcpy(p,"BT42",4);p[4]=1;p[5]=FOLLOW_ROLE;p[6]=1;p[7]=1;
    IT_Put32(p+8,boot_reset_csr);IT_Put32(p+12,follow_app.trace.boot);
    IT_Put32(p+16,HAL_GetUIDw0());IT_Put32(p+20,HAL_GetUIDw1());IT_Put32(p+24,HAL_GetUIDw2());
    IT_Put32(p+28,DBGMCU->IDCODE);IT_Put32(p+32,SystemCoreClock);
    IT_Put32(p+36,HAL_RCC_GetHCLKFreq());IT_Put32(p+40,HAL_RCC_GetPCLK1Freq());IT_Put32(p+44,HAL_RCC_GetPCLK2Freq());
    IT_Put32(p+48,RCC->CR);IT_Put32(p+52,RCC->CFGR);IT_Put32(p+56,RCC->PLLCFGR);IT_Put32(p+60,RCC->CSR);
    IT_Put32(p+64,HSE_VALUE);IT_Put32(p+68,RCC->APB1ENR);IT_Put32(p+72,SCB->CPUID);IT_Put32(p+76,SCB->VTOR);
    IT_Put32(p+80,FOLLOW_VERSION);IT_Put32(p+84,SCB->CPACR);IT_Put32(p+88,RCC->CIR);
    IT_Put32(p+92,4);IT_Put32(p+96,249);IT_Put32(p+100,boot_reset_csr&0xfe000000U);
    IT_Put32(p+104,huart1.Init.BaudRate); /* No ADC/power voltage was measured. */
}
static void whole_imu_record(const HeadingSample *s,int result,uint32_t now) {
    unsigned i;float norm=0;
    if(!follow_app.trace.armed||follow_app.trace.frozen)return;
    whole_imu.polls++;if(result<0){whole_imu.io_fail++;return;}
    if(!result){whole_imu.no_sample++;return;}whole_imu.new_samples++;
    if(whole_imu.seen) {uint32_t gap=now-whole_imu.last_tick;if(gap>whole_imu.max_gap)whole_imu.max_gap=gap;}
    else whole_imu.first_tick=now;
    for(i=0;i<3;i++) {
        if(!whole_imu.seen||s->accel[i]<whole_imu.amin[i])whole_imu.amin[i]=s->accel[i];
        if(!whole_imu.seen||s->accel[i]>whole_imu.amax[i])whole_imu.amax[i]=s->accel[i];
        if(!whole_imu.seen||s->gyro[i]<whole_imu.gmin[i])whole_imu.gmin[i]=s->gyro[i];
        if(!whole_imu.seen||s->gyro[i]>whole_imu.gmax[i])whole_imu.gmax[i]=s->gyro[i];
        norm+=s->accel[i]*s->accel[i];
    }
    if(!whole_imu.seen||norm<whole_imu.norm_min)whole_imu.norm_min=norm;
    if(!whole_imu.seen||norm>whole_imu.norm_max)whole_imu.norm_max=norm;
    if(!whole_imu.seen||s->temperature<whole_imu.temp_min)whole_imu.temp_min=s->temperature;
    if(!whole_imu.seen||s->temperature>whole_imu.temp_max)whole_imu.temp_max=s->temperature;
    whole_imu.last=*s;whole_imu.last_tick=now;whole_imu.seen=1;
}
static void whole_imu_write(uint8_t out[128]) {
    unsigned i;memset(out,0,128);memcpy(out,"WS42",4);out[4]=1;out[5]=FOLLOW_ROLE;out[6]=whole_imu.seen;
    IT_Put32(out+8,whole_imu.polls);IT_Put32(out+12,whole_imu.new_samples);IT_Put32(out+16,whole_imu.no_sample);
    IT_Put32(out+20,whole_imu.io_fail);IT_Put32(out+24,whole_imu.max_gap);IT_Put32(out+28,whole_imu.last_tick);
    IT_Put32(out+32,whole_imu.first_tick);IT_PutFloat(out+36,whole_imu.norm_min);IT_PutFloat(out+40,whole_imu.norm_max);
    IT_PutFloat(out+44,whole_imu.temp_min);IT_PutFloat(out+48,whole_imu.temp_max);
    for(i=0;i<3;i++) {IT_PutFloat(out+52+4*i,whole_imu.amin[i]);IT_PutFloat(out+64+4*i,whole_imu.amax[i]);
        IT_PutFloat(out+76+4*i,whole_imu.gmin[i]);IT_PutFloat(out+88+4*i,whole_imu.gmax[i]);
        IT_PutFloat(out+100+4*i,whole_imu.last.gyro[i]);IT_PutFloat(out+112+4*i,whole_imu.last.accel[i]);}
    IT_PutFloat(out+124,whole_imu.last.temperature);
}
static void loop_diagnostic_write(uint8_t out[128],uint32_t now) {
    uint32_t irq=__get_PRIMASK();memset(out,0,128);memcpy(out,"LP42",4);out[4]=1;out[5]=FOLLOW_ROLE;
    out[6]=1; /* UART counters are cumulative since boot; loop counters are this run. */
    IT_Put32(out+8,now);IT_Put32(out+12,loop_diagnostic.loops);IT_Put32(out+16,loop_diagnostic.steps);
    IT_Put32(out+20,loop_diagnostic.polls);IT_Put32(out+24,loop_diagnostic.max_gap_cycles);
    IT_Put32(out+28,loop_diagnostic.max_duration_cycles);IT_Put32(out+32,loop_diagnostic.max_control_gap);
    IT_Put32(out+36,loop_diagnostic.max_imu_gap);__disable_irq();
    IT_Put32(out+40,uart_diagnostic.rx_bytes);IT_Put32(out+44,uart_diagnostic.ring_overflow);
    IT_Put32(out+48,uart_diagnostic.rx_error_callback);IT_Put32(out+52,uart_diagnostic.rearm_failed);
    IT_Put32(out+56,uart_diagnostic.recoveries);IT_Put32(out+60,uart_diagnostic.line_timeouts);
    IT_Put32(out+64,uart_diagnostic.line_invalid);IT_Put32(out+68,uart_diagnostic.tx_failed);
    IT_Put32(out+72,uart_diagnostic.tx_packets);IT_Put32(out+76,uart_diagnostic.tx_dump);IT_Put32(out+80,uart_diagnostic.tx_legacy);
    IT_Put32(out+84,(rx_head-rx_tail)&255U);IT_Put32(out+88,uart_diagnostic.max_ring_depth);__set_PRIMASK(irq);
    IT_Put32(out+92,follow_app.dump_offset);IT_Put32(out+96,follow_app.dump_mode);IT_Put32(out+100,huart1.ErrorCode);
    IT_Put32(out+104,huart1.gState);IT_Put32(out+108,huart1.RxState);IT_Put32(out+112,SystemCoreClock);
    IT_Put32(out+116,DWT->CYCCNT);IT_Put32(out+120,capture_generation);
}
static void diagnostic_completion_discard(void) {
    uint8_t p[8],status;uint32_t tick;unsigned budget=8;
    while(budget--&&FollowCAN_ReadDiagCompletion(p,&status,&tick)) {}
}
static void diagnostic_tx_discard(void) {
    FA_DiagnosticTxReset(&follow_app);diagnostic_completion_discard();
}
static void diagnostic_tx_retire(uint32_t now,uint32_t *last_diag,uint32_t *last_raw) {
    uint8_t p[8],status,kind;uint32_t tick;unsigned budget=8;
    FA_DiagnosticTxService(&follow_app,now);
    while(budget--&&FollowCAN_ReadDiagCompletion(p,&status,&tick)) {
        kind=FA_DiagnosticCompleted(&follow_app,p,status,now);
        if(kind==1)*last_diag=tick;else if(kind==2)*last_raw=tick;
    }
}
static void capture_watch(uint32_t now) {
    IMUTrace *t=&follow_app.trace;Heading *h=&follow_app.heading;
    IT_WatchEx(t,(uint8_t)AF_Busy(&follow_app.follow),h->state,h->error,h->fault.source,follow_app.follow.fault,now);
    if(t->generation!=capture_generation) {
        capture_generation=t->generation;capture_trigger_seen=0;
        diagnostic_tx_discard();FA_PacketDiagnosticReset(&follow_app);IT_RemoteBeginRun(&follow_app.remote_trace);
        memset(&loop_diagnostic,0,sizeof(loop_diagnostic));memset(&whole_imu,0,sizeof(whole_imu));
        loop_diagnostic.last_entry_cycles=DWT->CYCCNT;
        follow_app.rx_context_locked=0;memset(follow_app.rx_context,0,64);
        memcpy(follow_app.rx_context,"AR42",4);follow_app.rx_context[4]=1;follow_app.rx_context[5]=FOLLOW_ROLE;
        /* valid at +60 stays zero until a real AF RX observation exists. */
        BHI_CaptureStart(now);FollowCAN_CaptureStart(now);
        memcpy(t->context+320,boot_diagnostic,128);
        FA_ControlDiagnosticWrite(&follow_app,&control,now,3,t->context+1280);
        Motor_DiagnosticRawWrite(t->context+1408,now);
    }
    if(t->armed&&!t->frozen&&(!t->trend_count||(uint32_t)(now-t->last_trend)>=500U)) {
        uint32_t flags=(uint32_t)h->state|((uint32_t)h->error<<8)|((uint32_t)follow_app.follow.state<<16)|((uint32_t)follow_app.follow.fault<<24);
        float norm=sqrtf(h->raw.accel[0]*h->raw.accel[0]+h->raw.accel[1]*h->raw.accel[1]+h->raw.accel[2]*h->raw.accel[2]);
        IT_Trend(t,now,h->yaw,h->tilt_deg,h->estimated_tilt_deg,norm,follow_app.follow.target,follow_app.follow.rpm,flags,0);
    }
    if(t->triggered&&!capture_trigger_seen) {
        capture_trigger_seen=1;
        FollowCAN_CaptureFreeze(now,t->kind==3?0:((uint32_t)t->kind<<8)|t->reason);
        memcpy(t->context+576,entry_control,128);
        FA_ControlDiagnosticWrite(&follow_app,&control,now,2,t->context+704);
        memcpy(t->context+1216,follow_app.rx_context,64);follow_app.rx_context_locked=1;
        IT_Trend(t,now,h->yaw,h->tilt_deg,h->estimated_tilt_deg,
            sqrtf(h->raw.accel[0]*h->raw.accel[0]+h->raw.accel[1]*h->raw.accel[1]+h->raw.accel[2]*h->raw.accel[2]),
            follow_app.follow.target,follow_app.follow.rpm,0x80000000U,1);
    }
    if(t->triggered&&!t->context_ready&&(t->freeze_requested||(uint32_t)(now-t->trigger_tick)>=IT_POST_MS)) {
        Heading_DiagnosticWrite(h,t->context+64);BHI_DiagnosticWrite(t->context+448,now);
        Motor_DiagnosticRawWrite(t->context+832,now);loop_diagnostic_write(t->context+960,now);
        whole_imu_write(t->context+1088);FollowCAN_CaptureWrite(t->wire+IT_HEADER_BYTES,now);
        t->context_ready=1;IT_Service(t,now);
    }
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h) {
    uint16_t next;
    if(h->Instance!=USART1) return;
    uart_diagnostic.rx_bytes++;next=(uint16_t)((rx_head+1U)&255U);
    if(next==rx_tail) {rx_error=1;uart_diagnostic.ring_overflow++;}
    else {rx_ring[rx_head]=rx_byte; rx_head=next;
        if(((rx_head-rx_tail)&255U)>uart_diagnostic.max_ring_depth)uart_diagnostic.max_ring_depth=(rx_head-rx_tail)&255U;}
    if(HAL_UART_Receive_IT(h,&rx_byte,1)!=HAL_OK) {rx_error=1;uart_diagnostic.rearm_failed++;}
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) { if(h->Instance==USART1) {rx_error=1;uart_diagnostic.rx_error_callback++;} }
static void receive_commands(uint32_t now) {
    unsigned budget=64;
    if(rx_error) {
        uart_diagnostic.recoveries++;
        MP_Stop(&control,5);
        FA_Stop(&follow_app,&control,AF_STOPPED);
        HAL_UART_AbortReceive(&huart1);
        __disable_irq(); rx_tail=rx_head; rx_error=0; __enable_irq();
        line_length=0; discard_line=1;
        if(HAL_UART_Receive_IT(&huart1,&rx_byte,1)!=HAL_OK) rx_error=1;
    }
    if(line_length && (uint32_t)(now-line_tick)>500U) {line_length=0; discard_line=1;uart_diagnostic.line_timeouts++;}
    while(rx_tail!=rx_head && budget--) {
        uint8_t b=rx_ring[rx_tail]; rx_tail=(uint16_t)((rx_tail+1U)&255U);
        line_tick=now;
        if(b=='\n') {
            if(!discard_line && line_length) {
                int handled;line[line_length]=0;
                handled=FA_Command(&follow_app,&control,line,now);
                if(!handled)MP_Command(&control,line,now);
            }
            line_length=0; discard_line=0;
        } else if(b!='\r') {
            if(b<32 || b>126 || line_length>=sizeof(line)-1) {discard_line=1; line_length=0;uart_diagnostic.line_invalid++;}
            if(!discard_line) line[line_length++]=(char)b;
        }
    }
}
int main(void) {
    uint32_t last_control,last_telemetry,last_imu,last_link,last_diagnostic;
    uint32_t recalibrate_tick=0,last_session=0,last_trace=0;
    uint8_t last_link_state=255,last_phase=255;
    uint8_t previously_running=0;
    GPIO_InitTypeDef key={0};
    boot_reset_csr=RCC->CSR;__HAL_RCC_CLEAR_RESET_FLAGS();
    HAL_Init(); SystemClock_Config(); MX_GPIO_Init(); MX_USART1_UART_Init();
#if FOLLOW_ROLE == FOLLOW_ROLE_CHASSIS
    MX_CAN1_Init();
#endif
    MX_CAN2_Init();
    key.Pin=GPIO_PIN_0; key.Mode=GPIO_MODE_INPUT; key.Pull=GPIO_PULLUP; HAL_GPIO_Init(GPIOA,&key);
    MP_Init(&control);
    /* Timestamp CAN measurements at core-clock resolution. Unsigned cycle
     * differences tolerate CYCCNT wrap; the millisecond guard detects gaps. */
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    control.sample_clock_hz=SystemCoreClock;
#if FOLLOW_ROLE == FOLLOW_ROLE_CHASSIS
    can_filter_init();
    Motor_AbortPending();Motor_SendCurrents(control.output); /* Zero before sensor boot delays. */
#endif
    FA_Init(&follow_app,&control,BHI_Seed(),HAL_GetTick());
    boot_diagnostic_init();
    BHI_AttachTrace(&follow_app.trace);
    if(!BHI_Init())Heading_Fail(&follow_app.heading,HEADING_IO,HAL_GetTick());
    else Heading_Init(&follow_app.heading,HAL_GetTick());
    if(!FollowCAN_Init())AF_Stop(&follow_app.follow,AF_BUS);
    telemetry.tail[0]=0; telemetry.tail[1]=0; telemetry.tail[2]=0x80; telemetry.tail[3]=0x7f;
    if(HAL_UART_Receive_IT(&huart1,&rx_byte,1)!=HAL_OK) Error_Handler();
    last_control=last_telemetry=last_imu=last_link=last_diagnostic=HAL_GetTick();
    /* Independent watchdog (~0.5 s nominal) resets a stalled main loop to zero speed. */
    IWDG->KR=0xCCCC; /* Start LSI before waiting for register updates. */
    IWDG->KR=0x5555; IWDG->PR=4; IWDG->RLR=249;
    while(IWDG->SR) {}
    IWDG->KR=0xAAAA;
    for(;;) {
        uint32_t now=HAL_GetTick(),loop_entry=DWT->CYCCNT;
        if(follow_app.trace.armed&&!follow_app.trace.frozen) {
            uint32_t gap=loop_entry-loop_diagnostic.last_entry_cycles;
            if(gap>loop_diagnostic.max_gap_cycles)loop_diagnostic.max_gap_cycles=gap;
            loop_diagnostic.last_entry_cycles=loop_entry;loop_diagnostic.loops++;
        }
        /* Snapshot describes this main-loop entry, before commands/IMU/CAN/control.
         * It is copied into the trace only at the first observed trigger. */
        FA_ControlDiagnosticWrite(&follow_app,&control,now,1,entry_control);
        receive_commands(now);
        now=HAL_GetTick();
        if(follow_app.reset_link) {
            follow_app.reset_link=0;
            diagnostic_tx_discard();
            if(!FollowCAN_Reset())FA_LinkFault(&follow_app,&control);
            last_link_state=255;
        }
        if(follow_app.recalibrate==1) {
            uint8_t packet[8];
            /* Publish withdrawal before sensor initialization delays. Allow
             * CAN2's asynchronous cancel/STOP a bounded main-loop interval. */
            follow_app.recalibrate=2;recalibrate_tick=now;
            if(FA_LinkEnabled(&follow_app)) {
                FA_LinkPacket(&follow_app,now,packet);
                FollowCAN_Send(packet);
            }
        }
        if(follow_app.recalibrate==2&&(uint32_t)(now-recalibrate_tick)>=2U) {
            /* Stop/flush before the bounded initialization delays. No CAN1
             * peripheral is ever started by the handheld firmware. */
            follow_app.recalibrate=0;
#if FOLLOW_ROLE == FOLLOW_ROLE_CHASSIS
            Motor_AbortPending();Motor_SendCurrents(control.output);
#endif
            if(!BHI_Init())Heading_Fail(&follow_app.heading,HEADING_IO,HAL_GetTick());
            else Heading_Init(&follow_app.heading,HAL_GetTick());
            now=HAL_GetTick();last_control=last_imu=now;
        }
        if((uint32_t)(now-last_imu)>=2U) {
            HeadingSample sample;int result;
            if(follow_app.trace.armed&&!follow_app.trace.frozen) {
                uint32_t gap=now-loop_diagnostic.previous_imu;loop_diagnostic.polls++;
                if(loop_diagnostic.previous_imu&&gap>loop_diagnostic.max_imu_gap)loop_diagnostic.max_imu_gap=gap;
                loop_diagnostic.previous_imu=now;
            }
            last_imu=now;result=BHI_Read(&sample);
            if(result<0)Heading_Fail(&follow_app.heading,HEADING_IO,HAL_GetTick());
            else if(result>0)Heading_Update(&follow_app.heading,&sample,HAL_GetTick());
            now=HAL_GetTick();
            Heading_CheckFresh(&follow_app.heading,now);
            whole_imu_record(&sample,result,now);
            follow_app.gyro_events=BHI_GyroEvents();
            IT_Annotate(&follow_app.trace,follow_app.heading.yaw,follow_app.heading.estimated_tilt_deg,
                follow_app.heading.state,follow_app.heading.error,(uint8_t)follow_app.heading.diagnostic_live.branch,
                follow_app.heading.diagnostic_live.flags);
        }
        {
            uint8_t packet[8];uint32_t received;unsigned budget=4;
            while(budget--&&FollowCAN_Read(packet,&received)) {
                now=HAL_GetTick(); /* RX ISR may have crossed a millisecond boundary. */
                FA_LinkReceive(&follow_app,&control,packet,received,now);
            }
            /* Separate best-effort queue: never pass diagnostics to AF_ReceiveAt.
             * Bounded work after higher-priority control RX, even if flooded. */
            budget=2;
            while(budget--&&FollowCAN_ReadDiag(packet,&received)) {
                now=HAL_GetTick();
                FA_DiagnosticReceive(&follow_app,packet,received,now);
            }
            if(!FollowCAN_Healthy()) {
                FA_LinkFault(&follow_app,&control);
            }
        }
        if((uint32_t)(now-last_control)>=1U) {
            uint32_t dt=(uint32_t)(now-last_control); last_control=now;
            if(follow_app.trace.armed&&!follow_app.trace.frozen) {
                loop_diagnostic.steps++;if(dt>loop_diagnostic.max_control_gap)loop_diagnostic.max_control_gap=dt;
            }
            uint8_t key_down=(uint8_t)(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_RESET);
#if FOLLOW_ROLE == FOLLOW_ROLE_CHASSIS
            Motor_ReadFeedback(control.feedback);
            FA_Step(&follow_app,&control,now,key_down);
            MP_Step(&control,now,dt,key_down);
            if((control.mode!=MP_MODE_FOLLOW||follow_app.follow.stage!=AF_DRY)&&
               (hcan1.ErrorCode & (HAL_CAN_ERROR_BOF|HAL_CAN_ERROR_RX_FOV0))) MP_Stop(&control,4);
            if(previously_running && !control.speed&&!control.follow_brake) Motor_AbortPending();
            if(Motor_SendCurrents(control.output)!=HAL_OK) {
                /* No motor/ACK is required for the no-current DRY stage. */
                if(control.mode!=MP_MODE_FOLLOW||follow_app.follow.stage!=AF_DRY)MP_Stop(&control,4);
                Motor_AbortPending(); Motor_SendCurrents(control.output);
            }
            if(control.fault&&AF_Busy(&follow_app.follow))
                FA_Stop(&follow_app,&control,AF_MOTOR);
            previously_running=(uint8_t)(control.speed!=0||control.follow_brake);
#else
            (void)previously_running;(void)dt;
            FA_Step(&follow_app,&control,now,key_down);
#endif
            IWDG->KR=0xAAAA;
            FollowCAN_CaptureService(now);
        }
        capture_watch(HAL_GetTick());
        if(FA_LinkEnabled(&follow_app)&&((uint32_t)(now-last_link)>=FOLLOW_CAN_MS||
           last_link_state!=follow_app.follow.state||last_phase!=follow_app.follow.command_phase||
           last_session!=follow_app.follow.session)) {
            uint8_t packet[8];last_link=now;
            last_link_state=follow_app.follow.state;last_phase=follow_app.follow.command_phase;
            last_session=follow_app.follow.session;
            FA_LinkPacket(&follow_app,now,packet);
            if(!FollowCAN_Send(packet)) {
                FA_LinkFault(&follow_app,&control);
            }
        }
        FollowCAN_Service(HAL_GetTick());
        IT_RemoteService(&follow_app.remote_trace,HAL_GetTick());
        diagnostic_tx_retire(HAL_GetTick(),&last_diagnostic,&last_trace);
        if(follow_app.trace.armed&&!follow_app.trace.triggered&&
           (follow_app.heading.state==HEADING_ERROR||follow_app.follow.fault||!AF_Busy(&follow_app.follow)))
            capture_watch(HAL_GetTick());
        /* Submit diagnostics only after control work. A rejected opportunity
         * neither advances the fragment nor resets its immutable snapshot. */
        now=HAL_GetTick();
        if(!follow_app.diag_pending&&(uint32_t)(now-last_diagnostic)>=FOLLOW_DIAG_MS) {
            uint8_t packet[8];
            if(FA_DiagnosticPacket(&follow_app,now,packet)&&FollowCAN_SendDiag(packet)) {
                diagnostic_completion_discard();
                FA_DiagnosticSubmitted(&follow_app,packet,1,now);
            }
        }
        /* Frozen traces are sent ONLY while stopped, after ordinary control/status work.
         * Same isolated best-effort queue/ID; never interpreted as a control heartbeat. */
#if FOLLOW_ROLE == FOLLOW_ROLE_HANDHELD
        if(!follow_app.diag_pending&&!AF_Busy(&follow_app.follow)&&!control.speed&&!control.follow_armed&&
           (uint32_t)(now-last_trace)>=1U) {
            uint8_t packet[8];
            if(IT_Packet(&follow_app.trace,now,packet)&&FollowCAN_SendDiag(packet)) {
                diagnostic_completion_discard();
                FA_DiagnosticSubmitted(&follow_app,packet,2,now);
            }
        }
#else
        (void)last_trace;
#endif
        if(follow_app.dump_mode&&huart1.gState==HAL_UART_STATE_READY) {
            uint16_t size;
            if(FA_DumpPacket(&follow_app,&control,now,dump_packet,&size)) {
                if(HAL_UART_Transmit_IT(&huart1,dump_packet,size)!=HAL_OK) {
                    uart_diagnostic.tx_failed++;MP_Stop(&control,5);FA_Stop(&follow_app,&control,AF_STOPPED);
                } else {uart_diagnostic.tx_packets++;uart_diagnostic.tx_dump++;FA_DumpSent(&follow_app,now);}
            }
        }
        if(!follow_app.dump_mode&&(uint32_t)(now-last_telemetry)>=MP_TELEMETRY_MS && huart1.gState==HAL_UART_STATE_READY) {
            last_telemetry=now; FA_Telemetry(&follow_app,&control,now,telemetry.data);
            if(follow_app.view==9) {
                FollowCAN_Stats stats;FollowCAN_GetStats(&stats);
                telemetry.data[0]=(float)(stats.rx&0xffffU);telemetry.data[1]=(float)(stats.tx&0xffffU);
                telemetry.data[2]=(float)(stats.busy&0xffffU);telemetry.data[3]=(float)(stats.arbitration&0xffffU);
                telemetry.data[4]=(float)(stats.tx_error&0xffffU);telemetry.data[5]=(float)(stats.overflow&0xffffU);
                telemetry.data[18]=(float)stats.depth;telemetry.data[19]=(float)stats.peak;
                telemetry.data[20]=(float)stats.failed;telemetry.data[21]=(float)stats.tx_age;
                telemetry.data[23]=(float)(stats.invalid&0xffffU);
            }
            if(HAL_UART_Transmit_IT(&huart1,(uint8_t*)&telemetry,sizeof(telemetry))!=HAL_OK) {
                uart_diagnostic.tx_failed++;MP_Stop(&control,5);FA_Stop(&follow_app,&control,AF_STOPPED);
            } else {uart_diagnostic.tx_packets++;uart_diagnostic.tx_legacy++;FA_TraceTelemetrySent(&follow_app);}
        }
        if(follow_app.trace.armed&&!follow_app.trace.frozen) {
            uint32_t duration=DWT->CYCCNT-loop_entry;
            if(duration>loop_diagnostic.max_duration_cycles)loop_diagnostic.max_duration_cycles=duration;
        }
    }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the CPU, AHB and APB busses clocks
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}


void Error_Handler(void) { __disable_irq(); for(;;) {} }
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file,uint32_t line) { (void)file; (void)line; Error_Handler(); }
#endif
