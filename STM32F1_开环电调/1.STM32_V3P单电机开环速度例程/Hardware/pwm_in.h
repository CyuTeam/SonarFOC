/**
 * @file    pwm_in.h
 * @brief   PWM油门输入捕获模块头文件
 *          PA0双沿中断捕获(EXTI0) + TIM4自由跑1MHz时基
 *          输入源: CangyuShip主控TIM1电调信号(50Hz, 1000~2000us,
 *          1500us=停, 1000us=全速倒车, 2000us=全速前进, 与Thruster_Task约定一致)
 *          PA0为TIM2_CH1复用脚, 但TIM2已被三相PWM占用(15kHz中心对齐),
 *          无法用硬件输入捕获 → EXTI双沿+TIM4时间戳的软件捕获方案
 */

#ifndef __PWM_IN_H
#define __PWM_IN_H

#include "stm32f10x.h"

/* 合法帧判定窗(超出则该帧丢弃, 保持上一帧值) */
#define PWMIN_PULSE_MIN    800     /* 脉宽下限us(容差: 低于1000us满倒车) */
#define PWMIN_PULSE_MAX    2200    /* 脉宽上限us(容差: 高于2000us满前进) */
#define PWMIN_PERIOD_MIN   8000    /* 周期下限us(最高125Hz输入) */
#define PWMIN_PERIOD_MAX   30000   /* 周期上限us(最低33Hz输入) */

extern volatile uint16_t PWMIN_PulseUs;    /* 最近一次有效脉宽us(初值1500=停止位) */
extern volatile uint16_t PWMIN_PeriodUs;   /* 最近一次有效周期us */
extern volatile uint8_t  PWMIN_NewFrame;   /* 1=收到新有效帧(读后清零), OpenLoop_ESC据此判失控 */

void PWMIN_Init(void);

#endif
