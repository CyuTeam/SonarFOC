/**
 * @file    OpenLoop_ESC.h
 * @brief   开环V/F电调控制模块头文件
 *          PWM油门(PA0, 1000~2000us) → 双向油门-1~+1 → V/F开环:
 *          目标电频率=油门×上限, 电压U=U_MIN+k·|f|, 角度θ+=2π·f·Ts积分,
 *          SetPhaseVoltage(0,U,θ)扇区法SVPWM直接输出三相(复用DFOC.c, 勿改)
 *          状态机: IDLE(零矢量) → ALIGN(固定矢量拖转子对齐) → RUN(V/F运行)
 *          保护(2026-11-14精简后仅存三条): PWM失控100ms停车 / DRV nFAULT互锁 /
 *          电压天花板(OL_U_MAX+Vbus/√3); 电流采样仅遥测
 */

#ifndef __OPENLOOP_ESC_H
#define __OPENLOOP_ESC_H

#include "stm32f10x.h"

/* 状态机状态(遥测用) */
#define OL_STATE_IDLE    0   /* 停止: 三相CCR=0(零矢量), 等油门 */
#define OL_STATE_ALIGN   1   /* 对齐: 固定矢量θ=0拖转子到已知位置 */
#define OL_STATE_RUN     2   /* 运行: V/F角度积分开环输出 */
#define OL_STATE_FAULT   3   /* 过流故障锁存: 油门回零才能复位 */

extern float   OL_Throttle;   /* 遥测: 当前油门-1~+1(死区内为0) */
extern float   OL_FreqElec;   /* 遥测: 当前电频率Hz(带符号, 正=前进) */
extern uint8_t OL_State;      /* 遥测: 状态机(OL_STATE_xxx) */

void OpenLoop_Init(void);     /* 系统初始化(PWM/ADC/零飘/油门捕获, 替代FOC_Init) */
void OpenLoop_Tick(void);     /* 执行一步(15kHz, main循环TIM2_Flag节拍调用) */

#endif
