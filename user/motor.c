#include "motor.h"

#define LAIN1  GPIO_Pin_14   // PC14 左轮方向
#define LAIN2  GPIO_Pin_13   // PC13 左轮方向
#define RBIN1  GPIO_Pin_14   // PB14 右轮方向
#define RBIN2  GPIO_Pin_15   // PC15 右轮方向

#define PWM_MAX 999

void MOTOR_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitTypeDef GPIO_InitStruct;

    // ? 第一步：先拉低所有方向引脚，防止乱转
    GPIO_ResetBits(GPIOC, GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
    GPIO_ResetBits(GPIOB, GPIO_Pin_14);

    // ? 第二步：先关闭 STBY（拉低），初始化期间不让 TB6612 工作
    GPIO_ResetBits(GPIOA, GPIO_Pin_12);

    // 方向引脚初始化
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_14;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    // STBY 引脚初始化（此时仍为低，TB6612 禁用）
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_12;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    // PWM 引脚初始化
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStruct = {0};
    TIM_InternalClockConfig(TIM3);                           // ? TIM3
    TIM_TimeBaseStruct.TIM_Period          = PWM_MAX;
    TIM_TimeBaseStruct.TIM_Prescaler       = 72-1;
    TIM_TimeBaseStruct.TIM_RepetitionCounter = 0;
    TIM_TimeBaseStruct.TIM_CounterMode     = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStruct);             // ? TIM3
    TIM_ARRPreloadConfig(TIM3, ENABLE);                      // ? TIM3

    TIM_OCInitTypeDef TIM_OCInitStruct = {0};
    TIM_OCInitStruct.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStruct.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStruct.TIM_Pulse       = 0;
    TIM_OCInitStruct.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC3Init(TIM3, &TIM_OCInitStruct);                    // CH3 → PB0 右轮
    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC4Init(TIM3, &TIM_OCInitStruct);                    // ? 补上逗号 CH4 → PB1 左轮
    TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);

  
	
    TIM_Cmd(TIM3, ENABLE);
	GPIO_SetBits(GPIOA, GPIO_Pin_12);
}

/**
  * @brief  控制左轮电机速度
  * @param  speed: 范围 -999 到 999 (正数前进，负数后退)
  */
void Car_Speed_R(int16_t speed)
{
    // 1. 幅值限幅（安全第一，防止输入的数值超过 PWM 的最大值）
    if (speed >  PWM_MAX) speed =  PWM_MAX;
    if (speed < -PWM_MAX) speed = -PWM_MAX;

    // 2. 逻辑判断
    if (speed > 0) // 前进
    {
        GPIO_SetBits(GPIOC,   LAIN1);
        GPIO_ResetBits(GPIOC, LAIN2);
        TIM_SetCompare4(TIM3, speed);    // 左轮对应 TIM3 的通道 4
    }
    else if (speed < 0) // 后退
    {
        GPIO_ResetBits(GPIOC, LAIN1);
        GPIO_SetBits(GPIOC,   LAIN2);
        TIM_SetCompare4(TIM3, -speed);   // PWM 必须是正数，所以负数要取反
    }
    else // 停止
    {
        GPIO_ResetBits(GPIOC, LAIN1);
        GPIO_ResetBits(GPIOC, LAIN2);
        TIM_SetCompare4(TIM3, 0);
    }
}

/**
  * @brief  控制右轮电机速度
  * @param  speed: 范围 -999 到 999
  */
void Car_Speed_L(int16_t speed)
{
    if (speed >  PWM_MAX) speed =  PWM_MAX;
    if (speed < -PWM_MAX) speed = -PWM_MAX;

    if (speed > 0) // 前进
    {
        GPIO_SetBits(GPIOB,   RBIN1);
        GPIO_ResetBits(GPIOC, RBIN2);
        TIM_SetCompare3(TIM3, speed);    // 右轮对应 TIM3 的通道 3
    }
    else if (speed < 0) // 后退
    {
        GPIO_ResetBits(GPIOB, RBIN1);
        GPIO_SetBits(GPIOC,   RBIN2);
        TIM_SetCompare3(TIM3, -speed);
    }
    else // 停止
    {
        GPIO_ResetBits(GPIOB, RBIN1);
        GPIO_ResetBits(GPIOC, RBIN2);
        TIM_SetCompare3(TIM3, 0);
    }
}
