/**
 * @file    OpenLoop_ESC.h
 * @brief   开环V/F电调控制模块头文件 —— 六步换相版(2026-11-23改)
 *          调试串口油门('V'命令-1~+1) → V/F开环:
 *          目标电频率=油门×OL_F_Max('F'命令可改), 电压U=压频斜线('B'命令可覆盖),
 *          角度θ+=2π·f·Ts积分, 扇区k=⌊θ/60°⌋ → 六步表(源相PWM+沉相下桥常通+
 *          浮空相双低), 经TIM1上桥三路PWM(PA8/9/10)+下桥GPIO(PB13/14/15)输出
 *          状态机: 上电ALIGN(扇区0拖转子到30°, 5V/3s) → IDLE(全桥关断等油门)
 *          → RUN(起步角对齐位±90°电角度, V/F六步运行)
 *          换相死区: 先断后通(断路拍+开通拍, 同桥臂关→开间隔≥1个PWM周期
 *          +≥2µs栅极保护); 下桥无CHxN, 硬件互补本板不可实现(见pwm.c)
 */

#ifndef __OPENLOOP_ESC_H
#define __OPENLOOP_ESC_H

#include "stm32f10x.h"

/* 状态机状态(遥测用) */
#define OL_STATE_IDLE    0   /* 待命: 全桥关断, 等油门(上电对齐已完成) */
#define OL_STATE_ALIGN   1   /* 对齐: 扇区0(A+PWM/B−/C浮)拖转子到电角度30° */
#define OL_STATE_RUN     2   /* 运行: 起步角对齐位±90°超前 + V/F六步换相 */

extern float   OL_Throttle;   /* 遥测: 当前油门-1~+1 */
extern float   OL_FreqElec;   /* 遥测: 当前电频率Hz(带符号, 正=前进) */
extern float   OL_F_Max;      /* 遥测: 当前满油门电频率Hz('F'命令可改) */
extern float   OL_DF;         /* 遥测: 当前电频率爬升率Hz/s('D'命令可改) */
extern float   OL_AdvDeg;     /* 遥测: 当前满速换相超前角°('A'命令可改) */
extern float   OL_Uout;       /* 遥测: 当前输出电压V('B'覆盖时=覆盖值) */
extern float   OL_Rpm;        /* 遥测: 电频率换算机械rpm(给定值非实测) */
extern uint8_t OL_State;      /* 遥测: 状态机(OL_STATE_xxx) */

void OpenLoop_Init(void);     /* 系统初始化(六路桥臂输出, 替代FOC_Init) */
void OpenLoop_Tick(void);     /* 执行一步(15kHz, main循环TIM2_Flag节拍调用) */

#endif
