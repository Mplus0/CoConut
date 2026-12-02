#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

void Motor_Init(void);

/* 给左右轮的目标占空比，带符号：正数正转，负数反转，范围 ±MOTOR_PWM_MAX。
 * 内部会做限幅，调用方不用自己保护。 */
void Motor_SetDuty(int16_t left, int16_t right);

/* 单轮调速，调试点动测试用：id = 0 左轮，1 右轮 */
void Motor_SetDutySingle(uint8_t id, int16_t duty);

/* 主动刹车：IN1 = IN2 = 0，电机两端短接，比"不给 PWM"停得快 */
void Motor_Stop(void);

#endif /* __MOTOR_H */
