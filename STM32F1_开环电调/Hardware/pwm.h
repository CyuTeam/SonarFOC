/**
 * @file    pwm.h
 * @brief   PWM驱动模块头文件
 *          M1三相: TIM3_CH2(A相/PA7) + TIM3_CH1(B相/PA6) + TIM2_CH4(C相/PA3)
 *          中心对齐PWM 15kHz, TIM3与TIM2谷底同步启动(锁相)
 *          注: M1改版A/C引脚互换(旧版A=PA3/C=PA7), 仅通道映射对调, 锁相机制不变
 */

#ifndef __PWM_H
#define __PWM_H

#define PWM_ARR  2400.0f   /* 中心对齐ARR: 72MHz/(2*2400) = 15kHz, 分辨率2400 */

void PWM_Init(void);
void M1_PWM_A(float Compare);
void M1_PWM_B(float Compare);
void M1_PWM_C(float Compare);

#endif
