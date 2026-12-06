#ifndef COCONUT_CHASSIS_H
#define COCONUT_CHASSIS_H
#include "stm32f10x.h"

#define CHASSIS_IDLE      0u
#define CHASSIS_RUN       1u
#define CHASSIS_STOPPING  2u
#define CHASSIS_FAULT     3u

#define CHASSIS_FAULT_NONE       0u
#define CHASSIS_FAULT_TIMEOUT    1u
#define CHASSIS_FAULT_CONTROL    2u
#define CHASSIS_FAULT_UART       3u
#define CHASSIS_FAULT_ENCODER    4u
#define CHASSIS_FAULT_STALL      5u
#define CHASSIS_FAULT_DISABLED   6u

/* PID coefficients use unsigned Q0.001, side 0=logical left / 1=right. */
#define CHASSIS_PID_OK 0u
#define CHASSIS_PID_INVALID 1u
#define CHASSIS_PID_NOT_STOPPED 2u
uint8_t Chassis_SetPid(uint8_t side, uint8_t coefficient, uint16_t milli);
uint8_t Chassis_GetPid(uint8_t side, uint8_t coefficient, uint16_t *milli);
void Chassis_GetDuty(uint16_t *left, uint16_t *right);
void Chassis_Init(void);
void Chassis_Poll(void);             /* 每圈主循环检查超时 */
void Chassis_Task(void);             /* 约10ms，使用真实间隔测速 */
void Chassis_Stop(void);             /* 立即制动并锁存 */
void Chassis_TripFault(uint8_t fault);
uint8_t Chassis_Start(void);         /* 明确启动；重复START不重置运行 */
uint8_t Chassis_Takeover(void);      /* 本地限时减速，重复请求不延长 */
uint8_t Chassis_SetTargetSpeed(int16_t left_mm_s, int16_t right_mm_s);
uint8_t Chassis_GetState(void);
uint8_t Chassis_GetFault(void);
void Chassis_GetSpeed(float *left_mm_s, float *right_mm_s);
void Chassis_GetTargetSpeed(float *left_mm_s, float *right_mm_s);
#endif
