#include <servo.h>
#include <Delay.h>


/**
  * @brief  设置舵机角度
  * @param  Angle: 0 到 180
  */
void Servo_SetAngle(float Angle)
{
    // 映射公式：0°对应500(0.5ms), 180°对应2500(2.5ms)
    // 这里的计数单位是微秒 (us)
    uint16_t compare = (uint16_t)(Angle / 180.0 * 2000 + 500);
    TIM_SetCompare1(TIM3, compare);
}


void Servo_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; 
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_TimeBaseStructure.TIM_Period = 20000 - 1;       // ARR：自动重装载值 (20ms)
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1;      // PSC：预分频 (1MHz频率)
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);             

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;   

    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;              
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; 

    TIM_OC1Init(TIM3, &TIM_OCInitStructure);            

    TIM_Cmd(TIM3, ENABLE);
}


