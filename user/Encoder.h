#ifndef __ENCODER_H
#define __ENCODER_H
 
#include "stm32f10x.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>
 
extern volatile float Speed_Goal_L;
extern volatile float Speed_Goal_R;

extern volatile uint8_t odom_tx_flag;
extern void Send_Odometry(void);


// ===== 对外暴露的位姿变量（在 Encoder.c 中定义）=====
extern float x;        // 机器人X坐标（米）
extern float y;        // 机器人Y坐标（米）
extern float theta;    // 机器人朝向角（弧度）
 
// ===== 对外暴露的函数 =====
void  ENCODER_Init(void);       // 初始化左右编码器（TIM1 + TIM4）
void  Odometry_Update(void);    // 每10ms刷新速度和里程计（由TIM2中断调用）
void  Send_Odometry(void);      // 串口发送里程计数据给ROS2
void  TIM2_Init(void);          // 初始化10ms定时中断
 
float ENCODER_SpeedL(void);     // 获取左轮当前速度（m/s）
float ENCODER_SpeedR(void);     // 获取右轮当前速度（m/s）
 
// ===== control.c 中的速度PID控制函数（在TIM2中断里调用）=====

 
#endif
