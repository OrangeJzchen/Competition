#include "Encoder.h"
#include "delay.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "control.h"
#include "motor.h"
#include "uart.h"   // 使用 Serial_SendArray / Serial_SendByte


// ===================================================
// 速度目标值（由上位机通过串口写入，PID 以此为目标）
// ===================================================
volatile float Speed_Goal_L = 0.0f;
volatile float Speed_Goal_R = 0.0f;


// ===================================================
// PID 参数
// ===================================================
#define Speed_Kp   1000.0f
#define Speed_Ki    60.0f
#define Speed_Kd    0.0f


// ===================================================
// 里程计相关变量
// ===================================================
static int16_t left_count_last  = 0;
static int16_t right_count_last = 0;

float x     = 0.0f;   // 机器人 X 坐标（米）
float y     = 0.0f;   // 机器人 Y 坐标（米）
float theta = 0.0f;   // 机器人朝向角（弧度）


// ===================================================
// 速度变量（每 10ms 刷新一次，单位：m/s）
// 外部通过 ENCODER_SpeedL() / ENCODER_SpeedR() 访问
// ===================================================
static float speed_L = 0.0f;
static float speed_R = 0.0f;


// ===================================================
// 标志位：由 TIM2 中断置 1，由 main() 检查后清零并发送
// volatile 告诉编译器：这个变量会在中断里被修改，不要优化掉
// ===================================================
volatile uint8_t odom_tx_flag = 0;

// 内部计数器：TIM2 每 10ms 触发一次，计到 10 次（100ms）才置一次标志位
static uint8_t tim2_send_cnt = 0;


// ===================================================
// 小车物理参数
// ===================================================
#define WHEEL_DIAMETER  0.065f   // 轮径，单位：米（65mm）
#define WHEEL_BASE      0.105f    // 两后轮轴距，单位：米（105mm）
#define PPR             56000.0f  // 编码器每圈脉冲数（减速比 × 编码器线数）
#define SAMPLE_TIME     0.01f    // 采样周期：10ms


// ===================================================
// 内部函数声明
// ===================================================
static void ENCODER_L_Init(void);
static void ENCODER_R_Init(void);


// ===================================================
// 对外接口：速度读取
// ===================================================
float ENCODER_SpeedL(void) { return speed_L; }
float ENCODER_SpeedR(void) { return speed_R; }


// ===================================================
// 编码器初始化入口
// ===================================================
void ENCODER_Init(void)
{
    ENCODER_L_Init();
    ENCODER_R_Init();
}


// ===================================================
// 里程计 + 速度更新（每 10ms 由 TIM1 中断调用）
// ===================================================
void Odometry_Update(void)
{
    // 1. 读当前脉冲计数（强制转 int16_t，自动处理 65535→0 的溢出回绕）
    int16_t left_now  = (int16_t)TIM8->CNT;
    int16_t right_now = (int16_t)TIM4->CNT;

    // 2. 计算增量脉冲
    int16_t delta_left  = left_now  - left_count_last;
    int16_t delta_right = right_now - right_count_last;

    // 3. 更新上次计数
    left_count_last  = left_now;
    right_count_last = right_now;

    // 4. 脉冲数 → 位移（米）
    float dl = (float)delta_left  / PPR * 3.14159265f * WHEEL_DIAMETER;
    float dr = -(float)delta_right / PPR * 3.14159265f * WHEEL_DIAMETER;

    // 5. 计算速度（m/s）
    speed_L = dl / SAMPLE_TIME;
    speed_R = dr / SAMPLE_TIME;

    // 6. 计算位姿增量
    float ds     = (dl + dr) / 2.0f;
    float dtheta = (dr - dl) / WHEEL_BASE;

    // 7. 更新位姿（中点积分法，精度比直接积分高一点）
    theta += dtheta;
    x += ds * cosf(theta - dtheta / 2.0f);
    y += ds * sinf(theta - dtheta / 2.0f);
}


// ===================================================
// 里程计发送函数（在 main() 里调用，不在中断里调用！）
//
// 帧格式（共 23 字节）：
//   [0]    0xAA          帧头1
//   [1]    0xBB          帧头2
//   [2~5]  float x       X 坐标（小端，4字节）
//   [6~9]  float y       Y 坐标（小端，4字节）
//   [10~13] float theta  朝向角（小端，4字节）
//   [14~17] float speed_L 左轮速度（小端，4字节）
//   [18~21] float speed_R 右轮速度（小端，4字节）
//   [22]   0x55          帧尾
// ===================================================
void Send_Odometry(void)
{
    uint8_t buf[23];

    buf[0] = 0xAA;   // 帧头1
    buf[1] = 0xBB;   // 帧头2

    // memcpy 把 float（4字节）原封不动拷进发送缓冲区
    // STM32 是小端，树莓派也是小端，天然兼容，不需要字节序转换
    memcpy(&buf[2],  &x,       4);
    memcpy(&buf[6],  &y,       4);
    memcpy(&buf[10], &theta,   4);
    memcpy(&buf[14], &speed_L, 4);
    memcpy(&buf[18], &speed_R, 4);

    buf[22] = 0x55;  // 帧尾

    // 调用 uart.c 里已有的发送函数（内部使用 USART2）
    Serial_SendArray(buf, 23);
}


// ===================================================
// 电机回调（供 PID 结构体使用）
// ===================================================
void set_motorL_duty(int16_t duty)
{
    Car_Speed_L(duty);
}

void set_motorR_duty(int16_t duty)
{
    Car_Speed_R(duty);
}


// ===================================================
// PID 结构体初始化
// ===================================================
ParaPID_t pid_L = {
    .Kp      = Speed_Kp,
    .Ki      = Speed_Ki,
    .Kd      = Speed_Kd,
    .app_para = set_motorL_duty
};

ParaPID_t pid_R = {
    .Kp      = Speed_Kp,
    .Ki      = Speed_Ki,
    .Kd      = Speed_Kd,
    .app_para = set_motorR_duty
};



// ===================================================
// TIM1 中断服务函数（每 10ms 触发一次）
//
// 原则：中断里只做"必须在精确时间点做"的事
//       发送串口数据不是，所以只置标志位，交给 main() 处理
// ===================================================
void TIM1_UP_IRQHandler(void) 
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
    {
        // 1. 刷新速度 + 里程计（必须每 10ms 精确执行）
        Odometry_Update();
		
        // 2. 速度 PID 控制（必须每 10ms 精确执行）
		int16_t pid_out_L = Speed_Control(&pid_L,ENCODER_SpeedL(),Speed_Goal_L);     // 执行速度PID控制
		int16_t pid_out_R = Speed_Control(&pid_R,ENCODER_SpeedR(),Speed_Goal_R);
        // 3. 每 10 次中断（100ms）置一次发送标志位
        //    注意：这里绝对不调用 Send_Odometry()
        //    发送动作交给 main() 的 while(1) 去做
        tim2_send_cnt++;
        if (tim2_send_cnt >= 10)
        {
            tim2_send_cnt  = 0;
            odom_tx_flag   = 1;   // 只置标志位！
        }

        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}


// ===================================================
// 左轮编码器初始化：TIM8，引脚 PC6 / PC7
// ===================================================
static void ENCODER_L_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8,  ENABLE);

    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Pin  = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU;   // 上拉输入
    GPIO_Init(GPIOC, &GPIO_InitStruct);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period        = 65535;
    TIM_TimeBaseStructure.TIM_Prescaler     = 0;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
	TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM8, &TIM_TimeBaseStructure);

    TIM_ICInitTypeDef TIM_ICInitStructure;
    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_ICFilter = 0xF;       // 滤波，抗抖动
    TIM_ICInitStructure.TIM_Channel  = TIM_Channel_1;
    TIM_ICInit(TIM8, &TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel  = TIM_Channel_2;
    TIM_ICInit(TIM8, &TIM_ICInitStructure);

    TIM_EncoderInterfaceConfig(TIM8, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_SetCounter(TIM8, 0);
    TIM_Cmd(TIM8, ENABLE);
}


// ===================================================
// 右轮编码器初始化：TIM4，引脚 PB6 / PB7
// ===================================================
static void ENCODER_R_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4,  ENABLE);

    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Pin  = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &GPIO_InitStruct);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
	TIM_TimeBaseStructure.TIM_Period        = 65535;
    TIM_TimeBaseStructure.TIM_Prescaler     = 0;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);

    TIM_ICInitTypeDef TIM_ICInitStructure;
    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_ICFilter = 0xF;
    TIM_ICInitStructure.TIM_Channel  = TIM_Channel_1;
    TIM_ICInit(TIM4, &TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel  = TIM_Channel_2;
    TIM_ICInit(TIM4, &TIM_ICInitStructure);

    TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_SetCounter(TIM4, 0);
    TIM_Cmd(TIM4, ENABLE);
}


// ===================================================
// TIM1 初始化：10ms 定时中断
// 72MHz ÷ (71+1) = 1MHz，1MHz ÷ (9999+1) = 100Hz → 10ms
// ===================================================
void TIM1_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseStruct;
	TIM_TimeBaseStructInit(&TIM_TimeBaseStruct);
    TIM_TimeBaseStruct.TIM_Prescaler     = 71;
    TIM_TimeBaseStruct.TIM_Period        = 9999;
    TIM_TimeBaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStruct.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStruct.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStruct);

    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    NVIC_InitTypeDef NVIC_InitStruct;
    NVIC_InitStruct.NVIC_IRQChannel                   = TIM1_UP_IRQn;;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStruct.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStruct);

    TIM_Cmd(TIM1, ENABLE);
}

