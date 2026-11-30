#ifndef BSP_HEADING_H
#define BSP_HEADING_H
#include "heading.h"
#include "imu_trace.h"
/* BMI088 GYRO_BANDWIDTH low bits=3: 400Hz ODR, 47Hz low-pass.
 * Bit7 always reads 1 (datasheet 5.5.6); use one value for init and checks. */
#define BHI_GYRO_BANDWIDTH_REG 0x83U
#define BHI_GYRO_ODR_HZ 400U
#define BHI_GYRO_BANDWIDTH_HZ 47U
/* Bosch BMI088 DS001, GYRO_RANGE 0x0f: 0x01 = +/-1000dps,
 * 32.768LSB/(deg/s). Keep init, periodic validation and scaling together. */
#define BHI_GYRO_RANGE_REG 0x01U
#define BHI_GYRO_FULL_SCALE_DPS 1000.0f
#define BHI_ACCEL_RANGE_REG 0x01U
#define BHI_ACCEL_FULL_SCALE_G 6.0f
#define BHI_DIAG_GYRO_RANGE_VALID 0x04U
#define BHI_DIAG_GYRO_RANGE_SHIFT 3U
/* Init only while all motor currents are zero. Read: 1=new,0=not ready,-1=IO. */
int BHI_Init(void);
void BHI_AttachTrace(IMUTrace *trace);
int BHI_Read(HeadingSample *s);
uint32_t BHI_Seed(void);
void BHI_OnGyroReady(void);
uint32_t BHI_GyroEvents(void);
enum { BHI_DIAG_TXE=1,BHI_DIAG_RXNE=2,BHI_DIAG_BSY=3,
       BHI_DIAG_ID=4,BHI_DIAG_CONFIG=5 };
/* Observation only; no peripheral writes, sensor reads, retries or event ACK.
 * CaptureStart clears per-run counters/first failure, retains the latest existing
 * configuration observations. DRDY cycles timestamp ISR service, not the pin edge.
 * SI42/schema1 is exactly128 little-endian bytes; all cycle deltas wrap unsigned:
 * 0 magic[4],4 schema/u8,5 ok/u8,6 sensor_seen/u8,7 first_valid/u8;
 * 8 capture_tick/u32,12 now,16 read_attempts,20 accepted,24 duplicates,28 IO;
 * 32 DRDY count since capture,36 latest DRDY cycles,40 last read start cycles,
 * 44 last read end cycles,48 max read cycles,52 max DRDY gap cycles,
 * 56 max DRDY-to-read cycles,60 returns with no SPI sample (not-ok/no-pending);
 * 64 first phase/u8,65 accel/u8,66 reg/u8,67 read/u8,68 byte index/u16
 * (FFFF command,FFFE accel dummy,otherwise zero-based payload; BSY uses n);
 * 70 expected/u8,71 observed/u8,72 comparison mask/u8,73 value_valid/u8;
 * 74 latest config seen mask/u16,76 first SPI_SR/u32,80 first SPI_CR1,
 * 84 first tick,88 first cycles,92 transaction start,96 read start,
 * 100 first DRDY event count,104 latest config observation tick/u32;
 * 108 latest observed bytes[11]: accel00/40/41/7D/02,gyro0F/10/11/15/16/18;
 * 119 flags/u8: bit0 DRDY seen,bit1 read/DRDY count pairing was uncertain;
 * bit2 explicit configured conversion ranges valid, bits3..5 GYRO_RANGE
 * register encoding (0=2000,1=1000,2=500,3=250,4=125dps). This is the fixed
 * conversion configuration, not the latest possibly mismatching observed
 * register. Bits6..7 ACC_RANGE encoding (0=3g,1=6g,2=12g,3=24g).
 * Older SI42 blocks have bit2 clear and used +/-500dps and +/-3g.
 * 120 consumed DRDY count/u32,124 SystemCoreClock/u32.
 * Timeout expected/observed are zero with value_valid=0; SR identifies the wait.
 * Mismatch has actual compared value/mask with value_valid=1.
 * Config bytes are observations at different transaction times, never a
 * simultaneous register dump. A clear seen bit means unavailable, not zero. */
void BHI_CaptureStart(uint32_t now);
void BHI_DiagnosticWrite(uint8_t out[128],uint32_t now);
#endif
