#ifndef __USART_H
#define __USART_H

#include "stm32f10x.h"
#include <stdio.h>

#define RX_BUF_SIZE 128

uint8_t USART_ReadLine(char *out);

void USART1_Init(uint32_t baud);
void USART_SendByte(uint8_t byte);
void USART_SendString(const char *str, uint16_t len);
void USART_SendStringC(const char *str);

#endif
