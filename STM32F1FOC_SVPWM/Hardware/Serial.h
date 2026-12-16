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
extern volatile uint8_t M1_OL_Cmd;   /* V命令值21=开环转请求(12-14, 与485速度值21同语义) */
extern volatile uint16_t Serial_Timeout_Cnt;//丢控计数器, 串口ISR清零, main循环递增
extern volatile uint16_t Serial_RX_Lines;   //非空行计数: gt运行期间差值>0=用户中止(12-14)

/* ---- 环扫声呐干湿端链路(32字节定长二进制帧, USART3+RS485, 解析见Serial.c) ---- */
extern volatile uint8_t  Sonar_Link_Alive;   /* 1=近期收过有效帧(与调试口分线, 不再静音CSV) */
extern volatile uint8_t  Sonar_Mode;         /* 0停转 1固定位置 2固定速度 3开环转(速度值21, 12-14) */
extern volatile uint16_t Sonar_TargetCnt;    /* 位置目标count 0~4095(模式1) */
extern volatile int16_t  Sonar_SpdCmd;       /* 目标rpm带符号(模式2); 模式3=±21只取符号定开环方向 */
extern volatile uint16_t Sonar_Link_Tick;    /* 链路看门狗tick: main递增,收帧归零 */

void Serial_Init(u32 bound);
void Sonar_Link_Init(uint32_t bound);   /* USART3(PB10/11)+DMA1_CH3+PB9方向控制 */
void Sonar_SendReply(const uint8_t *r, uint16_t len);   /* USART3发帧(DE时序封装) */

/* 声呐链路诊断: ECHO=1时每收到一簇打#rx完整hexdump(USART1)+原样回发PB10;
   2026-11-06结案: "能收不能回"根因=芯片USART3外设损坏(PB11上信号正确但只收伪字节), 换芯片解决 → 置0回纯协议模式 */
#define SONAR_DEBUG_ECHO  0
/* 自环诊断(零外部依赖): DE常高(RO三态, PB11解除收发器顶托) + 12.5Hz自发4字节测试簇;
   跳线PB10↔PB11后 #sonar 的 cnt=4 b0=A5 持续增长 = USART3收发全链(含代码)自证; 验证完置0
   (2026-11-06自环已验证通过置0: 回接收态, 外部向USART3发什么→USART1原样回显+PB10原样回发) */
#define SONAR_DEBUG_SELF  0
extern volatile uint16_t Dbg_Sonar_Bursts;   /* IDLE簇计数(总) */
extern volatile uint16_t Dbg_Sonar_LastCnt;  /* 最近一簇字节数 */
extern volatile uint8_t  Dbg_Sonar_LastB0;   /* 最近一簇首字节 */
extern volatile uint16_t Dbg_Sonar_FE;       /* 帧错误计数 */
extern volatile uint16_t Dbg_Sonar_ORE;      /* 溢出计数 */
/* USART3 TX自证(2026-11-06七): 1=从PB10连续发应答样式测试帧(帧号递增), 电脑@115200收到
   正确字节=TX链+BRR+应答构造三合一实锤; 测完置0(与ECHO/SELF独立) */
#define SONAR_TX_TEST  0
extern volatile uint8_t Sonar_TX_Done;   /* 1=上帧已发完(TC中断置位); 连续发送测试的门控 */
void MYDMA1_Enable(DMA_Channel_TypeDef*DMA_CHx);
void Serial_SendString(const char* str);
void Serial_SendByte(uint8_t Byte);
void Serial_SendBuf(uint8_t *buf, uint16_t len);
void Serial_SendFloatNumber(float FloatNumber,uint8_t Int_Length, uint8_t Float_Length);

/* ---- 调试文本帧(2026-11-30): 0xA5 + ASCII整行(含\n) + 0x5A ----
   上位机按帧头帧尾切分调试文本, 与裸CSV遥测行(逗号数字流)区分; 行内容均
   为ASCII(无>0x7F字节), 帧内不会出现A5/5A碰撞, 无需转义。
   !!两个上下文变体, 用错会死锁:
   - Serial_SendFrame/FrameBuf = 主循环上下文(服务/boot/电机整定打印):
     先等在途异步帧(CSV)发完再阻塞发, 帧字节连续;
   - Serial_SendFrameISR = 仅限USART1_IRQHandler内(命令ack): !!绝不能等
     TXEIE——TXE中断与本ISR同源不重入, 等=死锁, 直接阻塞发(同IRQ互斥
     保证帧连续; 若CSV正在异步发送会被劈成两半围着帧, 丢一行CSV属既有
     行为, 帧本身完整)。 */
void Serial_SendFrame(const char *s);                    /* 调试帧: A5+null结尾整行+5A(主循环) */
void Serial_SendFrameBuf(const uint8_t *p, uint16_t len);/* 同上, sprintf缓冲版(主循环) */
void Serial_SendFrameISR(const char *s);                 /* 同上, USART1 ISR内ack专用(不等TXEIE) */

#endif
