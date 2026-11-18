/**
 * @file    pwm.h
 * @brief   PWM驱动模块头文件
 *          双电机6路PWM输出函数声明
 *          M0: TIM2 CH1/CH2/CH3, M1: TIM2 CH4 + TIM3 CH1/CH2
 */

#ifndef __PWM_H
#define __PWM_H


void PWM_Init(void);
void M0_PWM_A(float Compare);
void M0_PWM_B(float Compare);
void M0_PWM_C(float Compare);
void M1_PWM_A(float Compare);
void M1_PWM_B(float Compare);
void M1_PWM_C(float Compare);

#endif

