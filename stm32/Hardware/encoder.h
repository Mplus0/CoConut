#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"
#include "robot_config.h"   /* ENCODER_DEBUG_TOTAL 等宏在这里 */

#define ENC_LEFT    0
#define ENC_RIGHT   1

void    Encoder_Init(void);

/* 返回"上次调用到现在"的计数增量，内部已处理 16 位计数器回绕和方向取反。
 * 4 倍频计数：轮子往前转，返回值应为正。 */
int16_t Encoder_GetDelta(uint8_t id);

#if ENCODER_DEBUG_TOTAL
/* 标定用累计计数：手转轮子 N 圈，值 / N = 输出轴一圈的计数 = CPR × 减速比。
 * 对应 robot_config.h 里的 ENCODER_DEBUG_TOTAL 开关。 */
extern volatile int32_t g_enc_total_l;
extern volatile int32_t g_enc_total_r;
#endif

void    Encoder_Reset(void);

#endif /* __ENCODER_H */
