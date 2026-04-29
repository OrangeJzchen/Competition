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
    TIM_SetCompare3(TIM4, compare);
}


void Servo_Init(void)
{
	// 1. 开启时钟：GPIOB 和 TIM4
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    // 2. 配置 GPIO：PB8 设置为复用推挽输出 (AF_PP)
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; 
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // 3. 配置定时器基础参数 (TIM4)
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_TimeBaseStructure.TIM_Period = 20000 - 1;       // ARR：自动重装载值 (20ms)
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1;      // PSC：预分频 (1MHz频率)
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);

    // 4. 配置 PWM 模式：通道 3 (对应 PB8)
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);             
// 先赋初值，防止结构体垃圾值
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;   
// PWM模式1
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;                  // 初始占空比为0
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; 
// 高电平有效
    TIM_OC3Init(TIM4, &TIM_OCInitStructure);            
// 初始化通道3

    // 5. 使能定时器
    TIM_Cmd(TIM4, ENABLE);
}


