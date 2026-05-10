#ifndef __SERIAL_H__
#define __SERIAL_H__

#include "stm32f10x.h"
#include "stdio.h"

// Ê÷Ý®ÅÉ½âÎö
extern volatile uint8_t cmd_rx_flag;
extern volatile float   cmd_steering;
extern volatile float   cmd_vL;
extern volatile float   cmd_vR;

extern uint8_t Serial_TxPacket[];
extern char Serial_RxPacket[100];
extern uint8_t Serial_RxFlag;

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *arr, uint16_t len);
void Serial_SendString(char *String);
uint32_t Serial_Pow(uint32_t X, uint32_t Y);
void Serial_SendNumber(uint32_t number, uint8_t len);
void Serial_SendPacket(void);

uint8_t Serial_ReceiveByte(void);
uint8_t Serial_GetRxFlag(void);
uint8_t Serial_GetRxData(void);

void RGB_Init(void);

#endif 
