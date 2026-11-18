/**
 * @file    pwm.h
 * @brief   PWM驱动模块头文件
 *          M1三相: TIM3_CH1(B相/PA6, 两板不变) + A/C两相映射随板版M1_BOARD_V2:
 *            改版板 A=TIM3_CH2(PA7)/C=TIM2_CH4(PA3); 旧板 A=TIM2_CH4(PA3)/C=TIM3_CH2(PA7)
 *          中心对齐PWM 15kHz, TIM3与TIM2谷底同步启动(锁相), 锁相机制与板版无关
 */

#ifndef __PWM_H
#define __PWM_H

/* 板版选择(新旧板引脚差异只改这里, A/C映射+EN脚位+nFAULT三处全联动):
   1 = 改版板: A=PA7(TIM3_CH2) C=PA3(TIM2_CH4) EN=PA2 PC14=nFAULT
   0 = 旧板:   A=PA3(TIM2_CH4) C=PA7(TIM3_CH2) EN=PA8 无nFAULT
   2026-10-31置0(旧板在测); 2026-11-03改回1: 换改版板 */
#define M1_BOARD_V2  1

/* 电流采样湿端板开关(=1: 声呐探头湿端板, 其余电机引脚与改版板全一致), 两处联动:
   ①通道对调: PA4=IB/PA5=IA(原理图判读), Inlinecurrent.c注入组通道序对调
   ②增益符号对调: 湿端INA240极性A反B同=改版板(A同B反)的相反镜像, 增益取(-,+)
   (2026-11-05第二轮捕获V/I精确反平行180°定案: (+2,-2)在湿端=全局反号, 电流环正反馈钉死) */
#define M1_ADC_AB_SWAP  1

#define PWM_ARR  2400.0f   /* 中心对齐ARR: 72MHz/(2*2400) = 15kHz, 分辨率2400 */

void PWM_Init(void);
void M1_PWM_A(float Compare);
void M1_PWM_B(float Compare);
void M1_PWM_C(float Compare);

#endif
