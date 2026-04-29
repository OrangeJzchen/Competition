#ifndef __CONTROL_H__
#define __CONTROL_H__
 
#include "stm32f10x.h"
 
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float target;
    float last_error;
    float integral;
	void (*app_para)(int16_t);
}ParaPID_t;
 

 
// ===== 对外暴露的函数 =====
int16_t Speed_Control(ParaPID_t* tempPara, float current_speed, float target_speed);// PID执行函数（10ms中断中调用）


 
#endif
 
