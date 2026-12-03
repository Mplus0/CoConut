#ifndef COCONUT_UART_H
#define COCONUT_UART_H
#include "stm32f10x.h"
void Uart_Init(void);
uint8_t Uart_ReadByte(uint8_t *byte);
uint8_t Uart_WriteByte(uint8_t byte);
uint16_t Uart_GetOverflowCount(void);
uint16_t Uart_GetErrorCount(void);
#endif
