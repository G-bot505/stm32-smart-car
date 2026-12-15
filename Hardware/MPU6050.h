#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"

uint8_t MPU6050_Init(void);
uint8_t MPU6050_ReadYawRate(float *dps);

#endif
