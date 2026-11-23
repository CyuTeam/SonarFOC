/**
 * @file    pwm.h
 * @brief   六路桥臂输出驱动头文件(FOC驱动V2.0板引脚, 2026-11-23改版)
 *          上桥H(TIM1高级定时器PWM 15kHz): A=PA10/CH3, B=PA9/CH2, C=PA8/CH1
 *          下桥L(GPIO): A=PB15, B=PB14, C=PB13 —— 无定时器复用, 电平控制
 *          M1_PWM_x(): 写上桥CCR(0=关断, 预装载); M1_LOW_x(): 下桥电平
 */

#ifndef __PWM_H
#define __PWM_H

#define PWM_ARR  2400.0f   /* 中心对齐ARR: 72MHz/(2*2400) = 15kHz, 分辨率2400 */

void PWM_Init(void);
void M1_PWM_A(float Compare);   /* A相上桥H: PA10 = TIM1_CH3 */
void M1_PWM_B(float Compare);   /* B相上桥H: PA9  = TIM1_CH2 */
void M1_PWM_C(float Compare);   /* C相上桥H: PA8  = TIM1_CH1 */
void M1_LOW_A(uint8_t On);      /* A相下桥L: PB15 */
void M1_LOW_B(uint8_t On);      /* B相下桥L: PB14 */
void M1_LOW_C(uint8_t On);      /* C相下桥L: PB13 */

#endif
