/**
 * @file    Serial.h
 * @brief   串口通信模块头文件
 *          USART1 + DMA接收, 支持浮点数/字符串/字节发送
 *          帧头'B'设定M1目标电流Iq(单位A, 双电流环模式)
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

/* 丢控保护: 串口超时阈值(ms), 超过此时间无数据则Iq目标归零 */
#define SERIAL_TIMEOUT_MS     80
/* TIM2 = 15kHz, 1 tick = 1/15000 s, 所需tick数 = TIMEOUT_MS * 15 */
#define SERIAL_TIMEOUT_TICKS  ((uint16_t)((uint32_t)SERIAL_TIMEOUT_MS * 15))

extern float M1_Uq_Cmd;/* 串口接收的M1目标Iq电流(A, 默认0=上电静止; 沿用旧变量名) */
extern float M1_Spd_Cmd;/* 串口接收的M1目标转速(rpm, 默认0=上电静止; 正=机械count增方向) */
extern volatile uint16_t Serial_Timeout_Cnt;//丢控计数器, 串口ISR清零, main循环递增

/* ---- 环扫声呐干湿端链路(32字节定长二进制帧, 解析见Serial.c) ---- */
extern volatile uint8_t  Sonar_Link_Alive;   /* 1=近期收过有效帧: CSV遥测静音,文本命令旁路 */
extern volatile uint8_t  Sonar_Mode;         /* 0停转 1固定位置 2固定速度 */
extern volatile uint16_t Sonar_TargetCnt;    /* 位置目标count 0~4095(模式1) */
extern volatile int16_t  Sonar_SpdCmd;       /* 目标rpm带符号(模式2) */
extern volatile uint16_t Sonar_Link_Tick;    /* 链路看门狗tick: main递增,收帧归零 */

void Serial_Init(u32 bound);
void MYDMA1_Enable(DMA_Channel_TypeDef*DMA_CHx);
void Serial_SendString(const char* str);
void Serial_SendByte(uint8_t Byte);
void Serial_SendBuf(uint8_t *buf, uint16_t len);
void Serial_SendFloatNumber(float FloatNumber,uint8_t Int_Length, uint8_t Float_Length);

#endif
