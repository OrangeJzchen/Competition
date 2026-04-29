#include "uart.h"
#include "stdio.h"


uint8_t Serial_TxPacket[4];
char Serial_RxPacket[100];
uint8_t Serial_RxFlag;



void Serial_Init(void)
{
	// GPIO引脚初始化
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	// PA2初始化 TX
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_2;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_Init(GPIOA,&GPIO_InitStruct);
	// PA3初始化 RX
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_3;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_10MHz;
	GPIO_Init(GPIOA,&GPIO_InitStruct);
	// UART初始化
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
	
	USART_InitTypeDef USART_InitStruct;
	
	USART_InitStruct.USART_BaudRate = 115200;
	USART_InitStruct.USART_WordLength = USART_WordLength_8b;
	USART_InitStruct.USART_StopBits = USART_StopBits_1;
	USART_InitStruct.USART_Parity = USART_Parity_No;
	USART_InitStruct.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;	
	USART_Init(USART2,&USART_InitStruct);
	
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; 
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; 
	NVIC_Init(&NVIC_InitStructure);
	
	USART_Cmd(USART2,ENABLE);	
	
}
/***************  串口发送  ***************/

// 发送字节
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART2, Byte);
	while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == 0);	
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




/***************  中断服务函数  ***************/


void USART2_IRQHandler(void)
{
	static uint8_t RxState = 0;
	static uint8_t pRxPacket = 0;
	
	if(USART_GetITStatus(USART2, USART_IT_RXNE) == 1)
	{
		uint8_t RxData = USART_ReceiveData(USART2);
				
		if(RxState == 0)
		{
			if(RxData == '[' && Serial_RxFlag == 0)
			{
				RxState = 1;
				pRxPacket = 0;
			}
		}
		else if(RxState == 1)
		{
			if(RxData == ']')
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
	
		
		USART_ClearITPendingBit(USART2, USART_IT_RXNE);
	}
}




