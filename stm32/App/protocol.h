#ifndef COCONUT_PROTOCOL_H
#define COCONUT_PROTOCOL_H
#include "stm32f10x.h"
#define PROTOCOL_TARGETS  0x01u
#define PROTOCOL_COMMAND  0x02u
#define PROTOCOL_SPEEDS   0x81u
#define PROTOCOL_STATE    0x82u
#define PROTOCOL_PID_SET 0x03u
#define PROTOCOL_PID_GET 0x04u
#define PROTOCOL_SAMPLE  0x05u
#define PROTOCOL_PID_ACK 0x83u
#define PROTOCOL_PID_VALUE 0x84u
#define PROTOCOL_PID_ERROR 0x85u
#define PROTOCOL_SAMPLE_TARGETS 0x86u
#define PROTOCOL_SAMPLE_DUTY 0x87u
#define PROTOCOL_SAMPLE_TIME 0x88u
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
