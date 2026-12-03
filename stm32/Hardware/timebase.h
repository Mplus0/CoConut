#ifndef COCONUT_TIMEBASE_H
#define COCONUT_TIMEBASE_H

#include "stm32f10x.h"

/* 用 TIM1 做 1ms 时基。
 * 为什么不用 SysTick：江协的 Delay.c 会直接把 SysTick 的 LOAD/VAL 改掉做阻塞延时，
 * 两个一起用会互相打架。TIM1 在主循环里没有任何冲突，最省心。 */

void     Time_Init(void);
uint32_t Time_Millis(void);     /* 上电以来的毫秒数 */
uint8_t  Time_Flag10ms(void);   /* 到点返回 1 并清零，主循环轮询用 */
uint8_t  Time_Flag100ms(void);

#endif /* COCONUT_TIMEBASE_H */
