#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

void Motor_Init(void);
void Motor_SetLeft(int16_t pwm);
void Motor_SetRight(int16_t pwm);
void Motor_SetBoth(int16_t left, int16_t right);
void Motor_Stop(void);

#endif
