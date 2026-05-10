#include "motor.h"

#define LAIN1 GPIO_Pin_14
#define LAIN2 GPIO_Pin_15
#define RBIN1 GPIO_Pin_12
#define RBIN2 GPIO_Pin_13

#define PWM_MAX 999

void MOTOR_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB , ENABLE);
    GPIO_InitTypeDef GPIO_InitStruct;

    // ? 第一步：先拉低所有方向引脚，防止乱转
    GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);


    // ? 第二步：先关闭 STBY（拉低），初始化期间不让 TB6612 工作
    GPIO_ResetBits(GPIOB, GPIO_Pin_0);

    // 方向引脚初始化
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    // STBY 引脚初始化（此时仍为低，TB6612 禁用）
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_0;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    // PWM 引脚初始化
    GPIO_InitStruct.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStruct = {0};
    TIM_InternalClockConfig(TIM2);                           
    TIM_TimeBaseStruct.TIM_Period          = PWM_MAX;
    TIM_TimeBaseStruct.TIM_Prescaler       = 72-1;
    TIM_TimeBaseStruct.TIM_RepetitionCounter = 0;
    TIM_TimeBaseStruct.TIM_CounterMode     = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStruct);          
    TIM_ARRPreloadConfig(TIM2, ENABLE);                    

    TIM_OCInitTypeDef TIM_OCInitStruct = {0};
    TIM_OCInitStruct.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStruct.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStruct.TIM_Pulse       = 0;
    TIM_OCInitStruct.TIM_OCPolarity  = TIM_OCPolarity_High;

   // PA0 → TIM2_CH1 → 左轮PWM
	TIM_OC1Init(TIM2, &TIM_OCInitStruct);
	TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);

	// PA1 → TIM2_CH2 → 右轮PWM
	TIM_OC2Init(TIM2, &TIM_OCInitStruct);
	TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);

    TIM_Cmd(TIM2, ENABLE);
	GPIO_SetBits(GPIOB, GPIO_Pin_0);
}

/**
  * @brief  控制左轮电机速度
  * @param  speed: 范围 -999 到 999 (正数前进，负数后退)
  */
void Car_Speed_L(int16_t speed)
{
    // 1. 幅值限幅（安全第一，防止输入的数值超过 PWM 的最大值）
    if (speed >  PWM_MAX) speed =  PWM_MAX;
    if (speed < -PWM_MAX) speed = -PWM_MAX;

    // 2. 逻辑判断
    if (speed > 0) // 前进
    {
        GPIO_SetBits(GPIOB,   LAIN1);
        GPIO_ResetBits(GPIOB, LAIN2);
        TIM_SetCompare1(TIM2, speed);    // PA0	TIM2	CH1
    }
    else if (speed < 0) // 后退
    {
        GPIO_ResetBits(GPIOB, LAIN1);
        GPIO_SetBits(GPIOB,   LAIN2);
        TIM_SetCompare1(TIM2, -speed);   
    }
    else // 停止
    {
        GPIO_ResetBits(GPIOB, LAIN1);
        GPIO_ResetBits(GPIOB, LAIN2);
        TIM_SetCompare1(TIM2, 0);
    }
}

/**
  * @brief  控制右轮电机速度
  * @param  speed: 范围 -999 到 999
  */
void Car_Speed_R(int16_t speed)
{
    if (speed >  PWM_MAX) speed =  PWM_MAX;
    if (speed < -PWM_MAX) speed = -PWM_MAX;

    if (speed > 0) // 前进
    {
        GPIO_SetBits(GPIOB,   RBIN1);
        GPIO_ResetBits(GPIOB, RBIN2);
        TIM_SetCompare2(TIM2, speed);    // PA1	TIM2	CH2
    }
    else if (speed < 0) // 后退
    {
        GPIO_ResetBits(GPIOB, RBIN1);
        GPIO_SetBits(GPIOB,   RBIN2);
        TIM_SetCompare2(TIM2, -speed);
    }
    else // 停止
    {
        GPIO_ResetBits(GPIOB, RBIN1);
        GPIO_ResetBits(GPIOB, RBIN2);
        TIM_SetCompare2(TIM2, 0);
    }
}

