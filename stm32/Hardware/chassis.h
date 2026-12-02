#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "stm32f10x.h"

#define CHASSIS_IDLE     0u   /* 待机：电机抱死 */
#define CHASSIS_RUN      1u   /* 循迹中 */
#define CHASSIS_FAULT    2u   /* 通信中断/异常：已刹停 */

void    Chassis_Init(void);

/* 每 10ms 调用一次（主循环靠 Time_Flag10ms 驱动）。
 * 内部完成：读编码器 -> 算速度 -> 状态机 -> 偏差转差速 -> 双轮 PI -> 输出 PWM */
void    Chassis_Task(void);

uint8_t Chassis_GetState(void);
void    Chassis_GetSpeed(float *left, float *right);
float   Chassis_GetTurn(void);
int16_t Chassis_GetError(void);

/* 最近一帧的航向角（角度×100）。等于 LINK_HEADING_INVALID 表示该帧没有可用航向
 * （丢线 / 越界 / 还没收到过），不要当成 0 度用。 */
int16_t Chassis_GetHeading(void);

/* 停车锁存：1 = 收到过 02（停车）或找线超时，必须收到 01（起步）才解除。
 * 与 Chassis_GetState 的区别：GET_STATE 只告诉你"现在是 IDLE"，
 * 而这个告诉你"是暂时闲着，还是被锁死不许动"。 */
uint8_t Chassis_GetStopLatch(void);

/* ---------------- 语音模块用的三个入口（voice.c 解析事件，main.c 翻译成动作） ----------------
 * 这几个函数不碰串口，串口在 voice.c 里；这样底盘逻辑和"语音"这个来源解耦，
 * 以后要换成按键、遥控器，只要再写一个翻译层，底盘一行不用改 */
void    Chassis_SetSpeedScale(float Scale);   /* 0.5 = 龟速；变速跑传 0.667~1.333 */
void    Chassis_VoiceStart(void);             /* 解除锁存，进循迹 */
void    Chassis_VoiceStop(void);              /* 立即抱死 + 上锁 */
void    Chassis_VoiceTakeover(void);          /* 2.6s 线性减速到停 */

#endif /* __CHASSIS_H */
