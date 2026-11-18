/**
 * @file    Serial.h
 * @brief   串口通信模块头文件
 *          USART1 + DMA接收, 支持浮点数/字符串/字节发送
 *          通过帧头'A'/'B'区分双电机目标值
 */

#ifndef __SERIAL_H
#define __SERIAL_H

#include "stm32f10x.h"
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h> // 用于 isdigit 函数
#define DMA_Rec_Len1 100

/* 丢控保护: 串口超时阈值(ms), 超过此时间无数据则电机电流归零 */
#define SERIAL_TIMEOUT_MS     80
/* TIM2 = 15kHz, 1 tick = 1/15000 s, 所需tick数 = TIMEOUT_MS * 15 */
#define SERIAL_TIMEOUT_TICKS  ((uint16_t)((uint32_t)SERIAL_TIMEOUT_MS * 15))

extern char Serial_RxPacket[];
extern float M0_Target;//串口接收存放
extern float M1_Target;//串口接收存放
extern uint8_t FOC_Target_Updated;//二进制帧或文本帧解析完成标志
extern volatile uint16_t Serial_Timeout_Cnt;//丢控计数器, 串口ISR清零, main循环递增

void Serial_Init(u32 bound);
void MYDMA1_Enable(DMA_Channel_TypeDef*DMA_CHx);
void Serial_SendString(const char* str);
void Serial_SendByte(uint8_t Byte);
void Serial_SendBuf(uint8_t *buf, uint16_t len);
void Serial_SendFloatNumber(float FloatNumber,uint8_t Int_Length, uint8_t Float_Length);

#endif
