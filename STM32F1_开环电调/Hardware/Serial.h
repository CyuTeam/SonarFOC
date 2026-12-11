/**
 * @file    Serial.h
 * @brief   调试串口模块头文件(2026-11-23改版: FOC驱动V2.0板, PA2/PA3=USART2)
 *          USART2 + DMA接收, IDLE帧检测; 支持浮点数/字符串/字节发送
 *          文本命令: 'V'油门 / 'B'恒压覆盖 / 'F'满油门电频率 / 'D'电频率爬升率
 *                    / 'A'换相超前角(解析见Serial.c)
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

extern float M1_Uq_Cmd;   /* 'B'命令: 恒压覆盖V(0=无覆盖) */
extern float M1_Spd_Cmd;  /* 'V'命令: 开环油门-1~+1(0=停转) */
extern float M1_Fmax_Cmd; /* 'F'命令: 满油门电频率Hz(0=用编译默认) */
extern float M1_Df_Cmd;   /* 'D'命令: 电频率爬升率Hz/s(0=用编译默认) */
extern float M1_Adv_Cmd;  /* 'A'命令: 换相超前角°(0=关, 用编译默认) */

void Serial_Init(u32 bound);
void MYDMA1_Enable(DMA_Channel_TypeDef*DMA_CHx);
void Serial_SendString(const char* str);
void Serial_SendByte(uint8_t Byte);
void Serial_SendBuf(uint8_t *buf, uint16_t len);
void Serial_SendFloatNumber(float FloatNumber,uint8_t Int_Length, uint8_t Float_Length);

#endif
