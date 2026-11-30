#ifndef IMU_EVENT_H
#define IMU_EVENT_H
#include <stdint.h>
/* ISR records each short DRDY pulse. Main acknowledges only the snapshot it
 * actually read; an edge arriving during SPI is retained for the next read. */
typedef struct { volatile uint32_t count; uint32_t consumed; } IMU_Event;
static inline void IMU_Event_Init(IMU_Event *e) {e->count=0;e->consumed=0;}
static inline void IMU_Event_Signal(IMU_Event *e) {++e->count;}
static inline uint32_t IMU_Event_Count(const IMU_Event *e) {return e->count;}
static inline int IMU_Event_Pending(const IMU_Event *e,uint32_t snapshot) {return snapshot!=e->consumed;}
static inline void IMU_Event_Ack(IMU_Event *e,uint32_t snapshot) {e->consumed=snapshot;}
#endif
