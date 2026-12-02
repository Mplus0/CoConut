#ifndef __VOICE_H
#define __VOICE_H

#include "stm32f10x.h"

/**
  * 文件：voice.h
  * 功能：SU-03T 离线语音模块（USART3，PB10/PB11，9600 8N1）的驱动接口
  * 说明：语音模块只负责"告诉底盘该干什么"，不参与控制。
  *       一句话进来 -> 变成一个事件 -> 主循环里翻译成底盘动作。
  */

/* 语音事件编号。0 表示"没有事件"，1~5 对应 SU-03T 下发的 5 个命令字 */
#define VOICE_EVT_NONE        0u
#define VOICE_EVT_START       1u   /* 出发：解除停车锁存，进循迹 */
#define VOICE_EVT_STOP        2u   /* 停车：立即抱死并上锁（任何状态都生效） */
#define VOICE_EVT_TAKEOVER    3u   /* 接管：2.6s 线性减速到停，然后上锁 */
#define VOICE_EVT_CYCLE       4u   /* 自选1：变速跑（8s 一个循环，无限循环） */
#define VOICE_EVT_SLOW        5u   /* 自选2：龟速（0.5 倍巡航速度） */

void    Voice_Init(void);

/* 取走一个事件（取走即清）。没事件返回 VOICE_EVT_NONE。
 * 主循环每圈调用一次即可，非阻塞。 */
uint8_t Voice_Poll(void);

/* 向语音模块发一帧（让模块播报指定语音）。用轮询发送，最多等 20ms */
void    Voice_Send(uint8_t Cmd);

#endif /* __VOICE_H */
