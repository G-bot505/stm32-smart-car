#ifndef __MYI2C_H
#define __MYI2C_H

#include "stm32f10x.h"

void MyI2C_Init(void);
void MyI2C_Start(void);
void MyI2C_Stop(void);
void MyI2C_SendByte(uint8_t byte);
uint8_t MyI2C_ReceiveByte(void);
void MyI2C_SendAck(uint8_t ack);
uint8_t MyI2C_ReceiveAck(void);

void MyI2C_WriteReg(uint8_t addr, uint8_t reg, uint8_t data);
uint8_t MyI2C_ReadReg(uint8_t addr, uint8_t reg);
uint8_t MyI2C_ReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len);

#endif
