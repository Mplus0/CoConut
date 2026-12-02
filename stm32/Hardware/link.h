#ifndef __LINK_H
#define __LINK_H

#include "stm32f10x.h"

/* 指令帧（0xAB 开头）的指令码 */
#define LINK_CMD_NONE     0x00u
#define LINK_CMD_START    0x01u   /* AB 01 FE 55：起步 */
#define LINK_CMD_STOP     0x02u   /* AB 02 FD 55：停车（减速停，不掉电） */

void Link_Init(void);

/* 主循环里反复调用：把接收环形缓冲里的字节喂给解析状态机 */
void Link_Poll(void);

/* 有新偏差帧返回 1，并取出偏差值（int16，正负约定见 README） */
uint8_t Link_TakeError(int16_t *err);

/* 最近一帧的航向角（角度×100，例 2650 = 26.50°）。
 * 返回 LINK_HEADING_INVALID 表示这一帧没有可用航向（丢线/越界/还没收到），
 * 调用方要把它当"没有航向"，不能当 0 度用。 */
int16_t Link_GetHeading(void);

/* 航向字段被判为不合理的累计次数（调试：一直涨 = 与 B 的换算约定不一致） */
uint16_t Link_GetHeadingBadCount(void);

/* 收到"丢线哨兵"（0x7FFF）返回 1，读一次清一次 */
uint8_t Link_TakeLost(void);

/* 有新指令返回指令码，否则返回 LINK_CMD_NONE */
uint8_t Link_TakeCommand(void);

/* LINK_TIMEOUT_MS 内收到过有效帧返回 1 */
uint8_t Link_IsAlive(void);

/* 上行状态帧：BB + 状态 + 左速高 + 左速低 + 右速高 + 右速低 + 55 */
void Link_SendTelemetry(uint8_t state, int16_t left_speed, int16_t right_speed);

void Link_SendByte(uint8_t b);

/* 统计量，调试看串口质量用 */
uint16_t Link_GetBadFrameCount(void);
uint16_t Link_GetOverflowCount(void);

/* 视觉实际帧率（每秒有效帧数）。B 说他 20Hz，用这个验证，别信嘴。
 * 在 Keil 的 Watch 窗口里看 g_link_fps 即可。 */
uint8_t  Link_GetFps(void);
extern volatile uint8_t g_link_fps;

#endif /* __LINK_H */
