#ifndef __VOFA_XIEYI_H
#define __VOFA_XIEYI_H


#include "stm32f4xx_hal.h"
#include "main.h"
#include "stdio.h"
#include "string.h"
#include <stdlib.h>
#include <stdarg.h>
#include "usart.h"

void Send_SendString(UART_HandleTypeDef *huart, char *str);
void SendFloat(UART_HandleTypeDef *huart, float d);
void Send_SendString(UART_HandleTypeDef *huart, char *str);
uint8_t Serial_GetRxFlag(void);
void Serial_SendByte(uint8_t Byte);
uint32_t Serial_Pow(uint32_t x, uint32_t y);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_SendFloatNumber(float FloatNumber, uint8_t Int_Length, uint8_t Float_Length);
void Serial_SendPacket(void);
int fputc(int ch, FILE *f);
void Serial_Printf(char *format, ...);


#endif


