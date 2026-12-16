#ifndef __CONTROL_H
#define __CONTROL_H

void Control_SetTarget(float v, float w);
void Control_Goto(float x, float y);
void Control_SetCruiseCmps(unsigned speed);
unsigned Control_GetCruiseCmps(void);
void Control_Update(float dt);

#endif
