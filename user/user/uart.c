#include "uart.h"
#include "stdio.h"
#include <string.h> 

uint8_t Serial_TxPacket[4];
char Serial_RxPacket[100];
uint8_t Serial_RxFlag;

// ===== 树莓派二进制接收 =====
// 帧格式：[0xCC] [float steering 4字节] [float vL 4字节] [float vR 4字节] [0xDD]
#define CMD_FRAME_LEN  14   // 帧总长度
#define MAX_SPEED  1.1f		// 速度输出限幅

volatile uint8_t  cmd_rx_flag    = 0;    // 新指令到达标志
volatile float    cmd_steering   = 90.0f; // 舵机角度（0~180°，90为直行）
volatile float    cmd_vL         = 0.0f;  // 左轮目标速度
volatile float    cmd_vR         = 0.0f;  // 右轮目标速度


/***************  中断服务函数  ***************/


void USART1_IRQHandler(void)
{
	// ===== 字符串接收状态机（蓝牙遥控）=====
	static uint8_t RxState = 0;
	static uint8_t pRxPacket = 0;
	
	// ===== 二进制帧接收状态机（树莓派） =====
    static uint8_t  bin_state = 0;         // 0=等帧头, 1=收数据
    static uint8_t  bin_buf[CMD_FRAME_LEN];
    static uint8_t  bin_cnt  = 0;
	
	
	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
    {
        uint8_t RxData = USART_ReceiveData(USART1);

        // ===== 二进制帧解析 =====
        switch (bin_state)
        {
            case 0:  // 等待帧头 0xCC
                if (RxData == 0xCC)
                {
                    bin_buf[0] = RxData;
                    bin_cnt    = 1;
                    bin_state  = 1;
                }
                break;

            case 1:  // 收取剩余 10 字节
                bin_buf[bin_cnt++] = RxData;
                if (bin_cnt >= CMD_FRAME_LEN)
                {
                    // 验证帧尾
                    if (bin_buf[CMD_FRAME_LEN - 1] == 0xDD)
                    {
                        // 解析三个 float（小端，直接 memcpy）
                        float tmp_steer, tmp_vL, tmp_vR;
                        memcpy(&tmp_steer, &bin_buf[1], 4);
                        memcpy(&tmp_vL,    &bin_buf[5], 4);
                        memcpy(&tmp_vR,    &bin_buf[9], 4);  
                        // bin_buf[13] == 0xDD（帧尾）
						
						if (tmp_vL >  MAX_SPEED) tmp_vL =  MAX_SPEED;
						if (tmp_vL < -MAX_SPEED) tmp_vL = -MAX_SPEED;
						if (tmp_vR >  MAX_SPEED) tmp_vR =  MAX_SPEED;
						if (tmp_vR < -MAX_SPEED) tmp_vR = -MAX_SPEED;
						
                        cmd_steering = tmp_steer;
                        cmd_vL       = tmp_vL;
                        cmd_vR       = tmp_vR;
                        cmd_rx_flag  = 1;
                    }
                    // 无论对错，重置状态机
                    bin_state = 0;
                    bin_cnt   = 0;
                }
                break;
        }

        // ===== 字符串解析（蓝牙遥控）=====
        if (RxState == 0)
        {
            if (RxData == '[' && Serial_RxFlag == 0)
            {
                RxState   = 1;
                pRxPacket = 0;
            }
        }
        else if (RxState == 1)
        {
            if (RxData == ']')
            {
                RxState = 0;
                Serial_RxPacket[pRxPacket] = '\0';
                Serial_RxFlag = 1;
            }
            else
            {
                Serial_RxPacket[pRxPacket] = RxData;
                pRxPacket++;
            }
        }

        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}


/***************  串口发送  ***************/

// 发送字节
void Serial_SendByte(uint8_t Byte)
{
	GPIO_ResetBits(GPIOB, GPIO_Pin_10);
	GPIO_ResetBits(GPIOB, GPIO_Pin_11);
	USART_SendData(USART1, Byte);
	while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == 0);	
	GPIO_SetBits(GPIOB, GPIO_Pin_10);
	GPIO_SetBits(GPIOB, GPIO_Pin_11);
}
	
// 发送数组
void Serial_SendArray(uint8_t *arr, uint16_t len)
{
	uint16_t i;
	for(i=0; i < len; i++)
	{
		Serial_SendByte(arr[i]);
	}
}

// 发送字符串
void Serial_SendString(char *String)
{
	uint8_t i;
	for(i=0; String[i] != 0; i++)
	{
		Serial_SendByte(String[i]);
	}
}

// 次方函数
uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while(Y--)
	{
		Result *= X;
	}
	return Result;
}

// 发送字符串格式数字
void Serial_SendNumber(uint32_t number, uint8_t len)
{
	uint8_t i;
	for(i=0; i < len; i++)
	{
		Serial_SendByte(number / Serial_Pow(10, len -i -1) %10 + '0');
	}
}
// printf重定向
int fputc(int ch, FILE *f)
{
	Serial_SendByte(ch);
	return ch;
}

/***************  串口接收  ***************/

// 接收字节
//uint8_t Serial_ReceiveByte(void)
//{
//    while(USART_GetFlagStatus(USART2, USART_FLAG_RXNE) == RESET);
//    return (uint8_t)USART_ReceiveData(USART2);
//}

// 接收数据 
//uint8_t Serial_GetRxData(void)
//{
//	return Serial_RxData;
//}

//uint8_t Serial_GetRxFlag(void)
//{
//	if(Serial_RxFlag == 1)
//	{
//		Serial_RxFlag = 0;
//		return 1;
//	}
//	return 0;
//}

void Serial_SendPacket(void)
{
	Serial_SendByte(0xFF);
	Serial_SendArray(Serial_TxPacket, 4);
	Serial_SendByte(0xFF);
}



void Serial_Init(void)
{
	// GPIO引脚初始化
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	// PA9初始化 TX
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_Init(GPIOA,&GPIO_InitStruct);
	// PA10初始化 RX
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_Init(GPIOA,&GPIO_InitStruct);
	// UART初始化
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	
	USART_InitTypeDef USART_InitStruct;
	
	USART_InitStruct.USART_BaudRate = 115200;
	USART_InitStruct.USART_WordLength = USART_WordLength_8b;
	USART_InitStruct.USART_StopBits = USART_StopBits_1;
	USART_InitStruct.USART_Parity = USART_Parity_No;
	USART_InitStruct.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;	
	USART_Init(USART1,&USART_InitStruct);
	
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; 
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; 
	NVIC_Init(&NVIC_InitStructure);
	
	USART_Cmd(USART1,ENABLE);	
	
}


void RGB_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE); // 开启时钟
   
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
	
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;      // 推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    
    // 默认关闭所有灯（假设低电平点亮，则初始给高电平）
    GPIO_SetBits(GPIOC, GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12);
}
