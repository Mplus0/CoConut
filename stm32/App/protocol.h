#ifndef COCONUT_PROTOCOL_H
#define COCONUT_PROTOCOL_H
#include "stm32f10x.h"
#define PROTOCOL_TARGETS  0x01u
#define PROTOCOL_COMMAND  0x02u
#define PROTOCOL_SPEEDS   0x81u
#define PROTOCOL_STATE    0x82u
#define PROTOCOL_START    0x01u
#define PROTOCOL_STOP     0x02u
#define PROTOCOL_TAKEOVER 0x03u
void Protocol_Init(void);
void Protocol_Poll(void);
void Protocol_SendStatus(void);
uint16_t Protocol_GetBadCount(void);
uint16_t Protocol_GetRejectedCount(void);
uint8_t Protocol_GetLastCommand(void);
#endif
