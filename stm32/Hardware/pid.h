#ifndef __PID_H
#define __PID_H

#include "stm32f10x.h"

typedef struct
{
    float kp;
    float ki;
    float kd;
    float i_term;       /* 积分累计 */
    float i_max;        /* 积分限幅（绝对值） */
    float out_max;      /* 输出限幅（绝对值） */
    float prev_meas;    /* 上一次测量值，用于"微分先行" */
    float out;
} PID_t;

void  PID_Init(PID_t *p, float kp, float ki, float kd, float i_max, float out_max);
void  PID_Reset(PID_t *p);
float PID_Update(PID_t *p, float target, float meas, float dt);

#endif /* __PID_H */
