#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "stm32f10x.h"

void MOTOR_Init(void);
void Car_Speed_L(int16_t speed);  // ¿ØÖÆ×óÂÖ
void Car_Speed_R(int16_t speed); // ¿ØÖÆÓÒÂÖ

#endif 
