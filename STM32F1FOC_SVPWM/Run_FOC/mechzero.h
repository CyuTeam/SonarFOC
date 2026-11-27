/**
 * @file    mechzero.h
 * @brief   M1探头机械朝向零位Flash存储(2026-11-21)
 *
 * 与DFOC.c的M1_zero_elc_Angle(电角度域, xPPxDIR后)无关: 本模块存的是
 * "探头基准朝向对应的AS5600原始count"(0~4095), 用于声呐链路上下行角度
 * 的相对化(上报=(count-零位)mod4096, 下发目标=(角+零位)&0xFFF)。
 *
 * 标定: 手动摆探头到基准朝向 → 串口发'zp\n' → ISR置M1_MechZero_Req →
 *   主循环MechZero_Service消费(CCR归零制动→静止校验→采样均值→写末页)。
 * 上电: MechZero_Init只读不擦; 无记录/损坏→零位=0, 上报退化为裸count(向后兼容)。
 *
 * 注意: 本页(0x0800FC00)曾规划给HEAD版zerostore.c(电零位, 已回滚撤销),
 * 如将来恢复两套共存, 须协调页内偏移(页擦除是整页1KB)。
 */

#ifndef __MECHZERO_H
#define __MECHZERO_H

#include "stm32f10x.h"

#define MZ_PAGE_ADDR    0x0800FC00UL   /* F103C8末页1KB, IROM缩到0xFC00后代码不会侵占 */
#define MZ_MAGIC        0x315A504DUL   /* "MPZ1"风格: 区分0xFF/垃圾/旧zerostore记录 */
#define MZ_VER          1

#define MZ_COAST_MS     600   /* zp撤PWM短路制动+手摆位等待ms */
#define MZ_SAMPLE_N     64    /* 采样次数 */
#define MZ_SAMPLE_ITV_MS 5    /* 采样间隔(顺带保持AS5600毛刺滤波连续喂数) */
#define MZ_STILL_THRESH 5    /* 静止判据: 采样窗圆极差最大count(约0.44deg) */

/* 零位记录(16字节=8半字, 页首偏移0; 字段小端手工拼装, 不做结构体对齐假设) */
struct MZ_Rec {
	uint32_t magic;        /* MZ_MAGIC */
	uint16_t ver;          /* 布局版本 */
	uint16_t zero_cnt;     /* 机械零位count 0..4095 */
	uint16_t spread_cnt;   /* 标定时采样窗圆极差(count, 质量观测) */
	uint16_t cals;         /* 累计标定次数(擦写寿命观测, F1额定1万次) */
	uint16_t crc;          /* CRC16-CCITT(0x1021/初值0xFFFF), 覆盖前12字节 */
	uint16_t rsvd;         /* 编程0xFFFF凑整16字节 */
};

extern volatile uint16_t M1_MechZero;       /* 当前机械零位count(0..4095); 0=未标定 */
extern volatile uint8_t  M1_MechZero_Valid; /* 1=Flash记录有效 0=无/损坏(zero=0,回退裸count) */
extern volatile uint8_t  M1_MechZero_Req;   /* zp请求: USART1 ISR置1, 主循环消费后清0 */

void    MechZero_Init(void);     /* 上电读Flash一次, 打印状态行(只读不擦,任意时刻安全) */
void    MechZero_Service(void);  /* 主循环每周期调用, 无请求零开销 */
uint8_t MechZero_Read(struct MZ_Rec *out);                      /* 1=记录全项校验通过 */
uint8_t MechZero_Write(uint16_t zero_cnt, uint16_t spread_cnt); /* 1=擦+写+读回验证通过 */

#endif
