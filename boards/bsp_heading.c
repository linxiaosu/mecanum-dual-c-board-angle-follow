/* Board-C BMI088 wiring/config checked against RoboMaster official example 13:
 * https://github.com/RoboMaster/Development-Board-C-Examples/tree/master/13.spi_bmi088
 * SPI1 PB3 SCK/PB4 MISO/PA7 MOSI; PA4 accel CS, PB0 gyro CS.
 * Bounded register polling avoids adding DMA/IRQ ownership to this bare-metal app.
 */
#include "bsp_heading.h"
#include "main.h"
#include "imu_event.h"
#include <string.h>
static uint8_t ok;
static IMUTrace *trace;
void BHI_AttachTrace(IMUTrace *value) {trace=value;}
static uint32_t check_tick,last_sensor_time;
static uint8_t sensor_seen;
static IMU_Event gyro_event;
/* BHI_DIAGNOSTIC_BEGIN: side-channel state only, also used by host fixtures. */
static volatile uint32_t drdy_cycles,drdy_cycle_count,drdy_max_gap;
static volatile uint8_t drdy_seen;
static struct {
    uint32_t start,baseline,attempts,accepted,duplicates,io,no_sample;
    uint32_t read_start,read_end,max_read,max_latency,config_tick;
    uint16_t config_seen;
    uint8_t config_values[11],pair_uncertain;
    struct {
        uint32_t sr,cr1,tick,cycles,transaction_start,read_start,events;
        uint16_t byte;
        uint8_t valid,phase,accel,reg,read,expected,observed,mask,value_valid;
    } first;
} diagnostic;
static struct {uint32_t start;uint16_t byte;uint8_t accel,reg,read;} transaction;
static void diagnostic_exchange(uint8_t accel,uint8_t reg,uint8_t read,uint32_t start) {
    transaction.accel=accel;transaction.reg=reg;transaction.read=read;
    transaction.start=start;transaction.byte=0xffffU;
}
static void diagnostic_failure(uint8_t phase,uint8_t expected,uint8_t observed,uint8_t mask,uint8_t value_valid) {
    if(diagnostic.first.valid)return;
    diagnostic.first.valid=1;diagnostic.first.phase=phase;
    diagnostic.first.accel=transaction.accel;diagnostic.first.reg=transaction.reg;
    diagnostic.first.read=transaction.read;diagnostic.first.byte=transaction.byte;
    diagnostic.first.expected=expected;diagnostic.first.observed=observed;
    diagnostic.first.mask=mask;diagnostic.first.value_valid=value_valid;
    diagnostic.first.sr=SPI1->SR;diagnostic.first.cr1=SPI1->CR1;
    diagnostic.first.tick=HAL_GetTick();diagnostic.first.cycles=DWT->CYCCNT;
    diagnostic.first.transaction_start=transaction.start;
    diagnostic.first.read_start=diagnostic.read_start;
    diagnostic.first.events=IMU_Event_Count(&gyro_event);
}
static int diagnostic_mismatch(uint8_t accel,uint8_t reg,uint8_t observed,uint8_t expected,uint8_t mask,uint8_t phase) {
    static const uint8_t chips[11]={1,1,1,1,1,0,0,0,0,0,0};
    static const uint8_t regs[11]={0,0x40,0x41,0x7d,2,0x0f,0x10,0x11,0x15,0x16,0x18};
    unsigned i;int mismatch=(observed&mask)!=(expected&mask);
    for(i=0;i<11;i++)if(chips[i]==accel&&regs[i]==reg) {
        diagnostic.config_values[i]=observed;diagnostic.config_seen|=(uint16_t)(1U<<i);
        diagnostic.config_tick=HAL_GetTick();break;
    }
    if(mismatch)diagnostic_failure(phase,expected,observed,mask,1);
    return mismatch;
}
void BHI_CaptureStart(uint32_t now) {
    uint8_t values[11];uint16_t seen=diagnostic.config_seen;uint32_t config_tick=diagnostic.config_tick;
    memcpy(values,diagnostic.config_values,11);memset(&diagnostic,0,sizeof(diagnostic));
    memcpy(diagnostic.config_values,values,11);diagnostic.config_seen=seen;diagnostic.config_tick=config_tick;
    diagnostic.start=now;diagnostic.baseline=IMU_Event_Count(&gyro_event);drdy_max_gap=0;
}
void BHI_DiagnosticWrite(uint8_t out[128],uint32_t now) {
    memset(out,0,128);memcpy(out,"SI42",4);out[4]=1;out[5]=ok;out[6]=sensor_seen;out[7]=diagnostic.first.valid;
    IT_Put32(out+8,diagnostic.start);IT_Put32(out+12,now);IT_Put32(out+16,diagnostic.attempts);
    IT_Put32(out+20,diagnostic.accepted);IT_Put32(out+24,diagnostic.duplicates);IT_Put32(out+28,diagnostic.io);
    IT_Put32(out+32,IMU_Event_Count(&gyro_event)-diagnostic.baseline);IT_Put32(out+36,drdy_cycles);
    IT_Put32(out+40,diagnostic.read_start);IT_Put32(out+44,diagnostic.read_end);IT_Put32(out+48,diagnostic.max_read);
    IT_Put32(out+52,drdy_max_gap);IT_Put32(out+56,diagnostic.max_latency);IT_Put32(out+60,diagnostic.no_sample);
    out[64]=diagnostic.first.phase;out[65]=diagnostic.first.accel;out[66]=diagnostic.first.reg;out[67]=diagnostic.first.read;
    IT_Put16(out+68,diagnostic.first.byte);out[70]=diagnostic.first.expected;out[71]=diagnostic.first.observed;
    out[72]=diagnostic.first.mask;out[73]=diagnostic.first.value_valid;IT_Put16(out+74,diagnostic.config_seen);
    IT_Put32(out+76,diagnostic.first.sr);IT_Put32(out+80,diagnostic.first.cr1);IT_Put32(out+84,diagnostic.first.tick);
    IT_Put32(out+88,diagnostic.first.cycles);IT_Put32(out+92,diagnostic.first.transaction_start);
    IT_Put32(out+96,diagnostic.first.read_start);IT_Put32(out+100,diagnostic.first.events);
    IT_Put32(out+104,diagnostic.config_tick);memcpy(out+108,diagnostic.config_values,11);
    out[119]=(uint8_t)((drdy_seen?1U:0U)|(diagnostic.pair_uncertain?2U:0U)|
        BHI_DIAG_GYRO_RANGE_VALID|(BHI_GYRO_RANGE_REG<<BHI_DIAG_GYRO_RANGE_SHIFT)|
        (BHI_ACCEL_RANGE_REG<<6));
    IT_Put32(out+120,gyro_event.consumed);IT_Put32(out+124,SystemCoreClock);
}
/* BHI_DIAGNOSTIC_END */
void BHI_OnGyroReady(void) {
    uint32_t cycles=DWT->CYCCNT,gap=cycles-drdy_cycles;
    if(drdy_seen&&gap>drdy_max_gap)drdy_max_gap=gap;
    drdy_cycles=cycles;drdy_seen=1;
    IMU_Event_Signal(&gyro_event);drdy_cycle_count=IMU_Event_Count(&gyro_event);
}
uint32_t BHI_GyroEvents(void) {return IMU_Event_Count(&gyro_event);}
static int transfer(uint8_t tx,uint8_t *rx,uint32_t start) {
    uint32_t budget=SystemCoreClock/5000U; /* 200 us for the ENTIRE transaction. */
    while(!(SPI1->SR&SPI_SR_TXE))if((uint32_t)(DWT->CYCCNT-start)>budget) {diagnostic_failure(BHI_DIAG_TXE,0,0,0,0);return 0;}
    *(__IO uint8_t *)&SPI1->DR=tx;
    while(!(SPI1->SR&SPI_SR_RXNE))if((uint32_t)(DWT->CYCCNT-start)>budget) {diagnostic_failure(BHI_DIAG_RXNE,0,0,0,0);return 0;}
    *rx=*(__IO uint8_t *)&SPI1->DR;return 1;
}
static int exchange(uint8_t accel,uint8_t reg,uint8_t *data,unsigned n,uint8_t read) {
    GPIO_TypeDef *port=accel?GPIOA:GPIOB;uint16_t pin=accel?GPIO_PIN_4:GPIO_PIN_0;
    uint32_t start=DWT->CYCCNT;unsigned i;uint8_t dummy;int good=1;
    diagnostic_exchange(accel,reg,read,start);
    HAL_GPIO_WritePin(port,pin,GPIO_PIN_RESET);
    good=transfer((uint8_t)(reg|(read?0x80:0)),&dummy,start);
    if(good&&read&&accel) {transaction.byte=0xfffeU;good=transfer(0,&dummy,start);} /* Accelerometer dummy byte. */
    for(i=0;good&&i<n;i++) {transaction.byte=(uint16_t)i;good=transfer(read?0:data[i],read?&data[i]:&dummy,start);}
    while(good&&(SPI1->SR&SPI_SR_BSY))if((uint32_t)(DWT->CYCCNT-start)>SystemCoreClock/5000U) {transaction.byte=(uint16_t)n;diagnostic_failure(BHI_DIAG_BSY,0,0,0,0);good=0;}
    HAL_GPIO_WritePin(port,pin,GPIO_PIN_SET);
    if(!good)ok=0;
    return good;
}
static int write_reg(uint8_t accel,uint8_t reg,uint8_t value) {
    return exchange(accel,reg,&value,1,0);
}
static int config(uint8_t accel,uint8_t reg,uint8_t value) {
    uint8_t back=0;
    if(!write_reg(accel,reg,value))return 0;
    HAL_Delay(2);
    return exchange(accel,reg,&back,1,1)&&!diagnostic_mismatch(accel,reg,back,value,255,BHI_DIAG_CONFIG);
}
int BHI_Init(void) {
    GPIO_InitTypeDef g={0};uint8_t id;
    ok=0;sensor_seen=0;check_tick=HAL_GetTick();
    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);
    IMU_Event_Init(&gyro_event);
    memset(&diagnostic,0,sizeof(diagnostic));drdy_cycles=drdy_cycle_count=drdy_max_gap=0;drdy_seen=0;
    BHI_CaptureStart(check_tick);
    __HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_GPIOF_CLK_ENABLE();__HAL_RCC_SPI1_CLK_ENABLE();
    /* Heater PF6/TIM10 is explicitly OFF; first-stage firmware has no thermal PID. */
    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_RESET);
    g.Mode=GPIO_MODE_OUTPUT_PP;g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_LOW;
    g.Pin=GPIO_PIN_6;HAL_GPIO_Init(GPIOF,&g);
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_4,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_0,GPIO_PIN_SET);
    g.Mode=GPIO_MODE_OUTPUT_PP;g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;
    g.Pin=GPIO_PIN_4;HAL_GPIO_Init(GPIOA,&g);g.Pin=GPIO_PIN_0;HAL_GPIO_Init(GPIOB,&g);
    g.Mode=GPIO_MODE_AF_PP;g.Alternate=GPIO_AF5_SPI1;
    g.Pin=GPIO_PIN_3|GPIO_PIN_4;HAL_GPIO_Init(GPIOB,&g);
    g.Pin=GPIO_PIN_7;HAL_GPIO_Init(GPIOA,&g);
    /* Board-C gyro INT3 -> PC5. Active-low DRDY lasts only 280-400 us;
     * polling register 0x0a every 2ms can miss it (Bosch datasheet 4.7.2).
     * EXTI captures the falling edge without requiring main to catch its level. */
    __HAL_RCC_GPIOC_CLK_ENABLE();__HAL_RCC_SYSCFG_CLK_ENABLE();
    g.Pin=GPIO_PIN_5;g.Mode=GPIO_MODE_IT_FALLING;g.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC,&g);
    __HAL_RCC_SPI1_FORCE_RESET();__HAL_RCC_SPI1_RELEASE_RESET();
    /* 84 MHz / 32 = 2.625 MHz, mode 3, 8 bit, software CS. */
    SPI1->CR1=SPI_CR1_MSTR|SPI_CR1_SSM|SPI_CR1_SSI|SPI_CR1_CPOL|SPI_CR1_CPHA|
              SPI_CR1_BR_2|SPI_CR1_SPE;
    HAL_Delay(10);
    if(!exchange(1,0,&id,1,1)||!write_reg(1,0x7e,0xb6))return 0;
    HAL_Delay(50);
    /* A first CS edge selects SPI after accelerometer power-on/reset. */
    if(!exchange(1,0,&id,1,1)||!exchange(1,0,&id,1,1)||diagnostic_mismatch(1,0,id,0x1e,255,BHI_DIAG_ID))return 0;
    if(!write_reg(0,0x14,0xb6))return 0;
    HAL_Delay(50);
    if(!exchange(0,0,&id,1,1)||diagnostic_mismatch(0,0,id,0x0f,255,BHI_DIAG_ID))return 0;
    /* Accel +/-6g 800Hz normal; gyro +/-1000dps 400Hz ODR / 47Hz BW.
     * ODR/BW stay unchanged; SI42 identifies the fixed conversion ranges. */
    if(!config(1,0x7d,0x04)||!config(1,0x7c,0x00)||!config(1,0x40,0xab)||
       !config(1,0x41,BHI_ACCEL_RANGE_REG)||!config(0,0x0f,BHI_GYRO_RANGE_REG)||!config(0,0x10,BHI_GYRO_BANDWIDTH_REG)||
       !config(0,0x11,0x00)||!config(0,0x15,0x80)||
       !config(0,0x16,0x00)||!config(0,0x18,0x01))return 0;
    HAL_Delay(40);
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5);
    HAL_NVIC_ClearPendingIRQ(EXTI9_5_IRQn);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn,1,0);
    ok=1;HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);return 1;
}
static int16_t signed16(const uint8_t *d) {return (int16_t)((uint16_t)d[0]|((uint16_t)d[1]<<8));}
int BHI_Read(HeadingSample *s) {
    uint8_t a[9]={0},g[8]={0},t[2]={0},back,flags=0;unsigned i;int16_t raw;uint32_t time,events,start,edge_cycles,edge_count;int result=-1;
    if(!ok) {diagnostic.no_sample++;return -1;}
    events=IMU_Event_Count(&gyro_event);
    if(!IMU_Event_Pending(&gyro_event,events)) {diagnostic.no_sample++;return 0;}
    edge_cycles=drdy_cycles;edge_count=drdy_cycle_count;
    start=DWT->CYCCNT;
    diagnostic.read_start=start;diagnostic.attempts++;
    if(edge_count!=events)diagnostic.pair_uncertain=1;
    if(drdy_seen&&edge_count==events&&(uint32_t)(start-edge_cycles)<0x80000000U&&
       (uint32_t)(start-edge_cycles)>diagnostic.max_latency)diagnostic.max_latency=start-edge_cycles;
    if(trace) {trace->last_drdy_cycles=edge_count==events?edge_cycles:0;trace->last_read_cycles=start;}
    if(!exchange(0,0,g,8,1))goto io;flags|=IT_GYRO;
    if(diagnostic_mismatch(0,0,g[0],0x0f,255,BHI_DIAG_ID))goto io;
    if(!exchange(1,0x12,a,9,1))goto io;flags|=IT_ACCEL;
    if(!exchange(1,0x22,t,2,1))goto io;flags|=IT_TEMP;
    time=(uint32_t)a[6]|((uint32_t)a[7]<<8)|((uint32_t)a[8]<<16);
    if(sensor_seen&&time==last_sensor_time) {diagnostic.duplicates++;flags|=IT_DUPLICATE;result=0;goto done;}
    sensor_seen=1;last_sensor_time=time;
    if((uint32_t)(HAL_GetTick()-check_tick)>=20U) {
        check_tick=HAL_GetTick();flags|=IT_CONFIG;
        if(!exchange(1,0,&back,1,1)||diagnostic_mismatch(1,0,back,0x1e,255,BHI_DIAG_CONFIG)||
           !exchange(1,0x40,&back,1,1)||diagnostic_mismatch(1,0x40,back,0xab,255,BHI_DIAG_CONFIG)||
           !exchange(1,0x41,&back,1,1)||diagnostic_mismatch(1,0x41,back,BHI_ACCEL_RANGE_REG,255,BHI_DIAG_CONFIG)||
           !exchange(1,0x7d,&back,1,1)||diagnostic_mismatch(1,0x7d,back,4,255,BHI_DIAG_CONFIG)||
           !exchange(1,0x02,&back,1,1)||diagnostic_mismatch(1,0x02,back,0,5,BHI_DIAG_CONFIG)||
           !exchange(0,0x0f,&back,1,1)||diagnostic_mismatch(0,0xf,back,BHI_GYRO_RANGE_REG,255,BHI_DIAG_CONFIG)||
           !exchange(0,0x10,&back,1,1)||diagnostic_mismatch(0,0x10,back,BHI_GYRO_BANDWIDTH_REG,255,BHI_DIAG_CONFIG)||
           !exchange(0,0x11,&back,1,1)||diagnostic_mismatch(0,0x11,back,0,255,BHI_DIAG_CONFIG)||
           !exchange(0,0x15,&back,1,1)||diagnostic_mismatch(0,0x15,back,0x80,255,BHI_DIAG_CONFIG)||
           !exchange(0,0x16,&back,1,1)||diagnostic_mismatch(0,0x16,back,0,255,BHI_DIAG_CONFIG)||
           !exchange(0,0x18,&back,1,1)||diagnostic_mismatch(0,0x18,back,1,255,BHI_DIAG_CONFIG))goto io;
        flags|=IT_CONFIG_OK;
    }
    for(i=0;i<3;i++) {
        s->accel[i]=(float)signed16(a+i*2)*(BHI_ACCEL_FULL_SCALE_G*9.80665f/32768.0f);
        s->gyro[i]=(float)signed16(g+2+i*2)*(BHI_GYRO_FULL_SCALE_DPS/32768.0f);
    }
    raw=(int16_t)(((uint16_t)t[0]<<3)|(t[1]>>5));if(raw>1023)raw-=2048;
    s->temperature=(float)raw*0.125f+23.0f;
    IMU_Event_Ack(&gyro_event,events);diagnostic.accepted++;flags|=IT_ACCEPT;result=1;goto done;
io:
    diagnostic.io++;ok=0;flags|=IT_IO;
done:
    diagnostic.read_end=DWT->CYCCNT;
    if((uint32_t)(diagnostic.read_end-start)>diagnostic.max_read)diagnostic.max_read=diagnostic.read_end-start;
    IT_Record(trace,HAL_GetTick(),events,(uint32_t)(DWT->CYCCNT-start)/(SystemCoreClock/1000000U),flags,g,a,t);
    return result;
}
uint32_t BHI_Seed(void) {
    uint32_t start=HAL_GetTick(),value=0;
    __HAL_RCC_RNG_CLK_ENABLE();RNG->CR=RNG_CR_RNGEN;
    while((uint32_t)(HAL_GetTick()-start)<20U) {
        if(RNG->SR&(RNG_SR_CECS|RNG_SR_SECS))break;
        if(RNG->SR&RNG_SR_DRDY) {value=RNG->DR;break;}
    }
    RNG->CR=0;__HAL_RCC_RNG_CLK_DISABLE();return value;
}
