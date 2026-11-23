/**
 * @file    DFOC.h
 * @brief   纯SVPWM调制核头文件(2026-11-20极简化)
 *          扇区法SVPWM: SetPhaseVoltage(Ud,Uq,θ) → 三相占空比。
 *          2026-11-23六步改版: 正弦SVPWM路径保留作台架A/B对比(未被调用);
 *          Motor_en(DRV使能PA2)已删(新板FD6288无EN脚, PA2=USART2_TX)。
 */

#ifndef __DFOC_H
#define __DFOC_H

#include <math.h>
#include <stdlib.h>
#include "pwm.h"

/* 电机状态结构体(调试观测) */
struct Motor_{
	float Ua;       /* A相电压(SVPWM调制前) */
	float Ub;       /* B相电压 */
	float Uc;       /* C相电压 */
	float Ubeta;    /* beta轴电压 */
	float Ualpha;   /* alpha轴电压 */
	float dc_a;     /* A相占空比 */
	float dc_b;     /* B相占空比 */
	float dc_c;     /* C相占空比 */
};

extern struct Motor_ M1;                        /* M1实例(定义在DFOC.c) */
extern float voltage_power_supply;              /* 母线电压V(OpenLoop_Init设定) */
extern float M1_Uq;                             /* M1当前输出电压(V, 遥测) */

float constrain(float amt, float low, float high);
float UQ_Limit(void);                           /* SVPWM线性区上限 = Vbus/√3 */
void SetPhaseVoltage(float Ud, float Uq, float angle_el); /* 逆Park(Ud,Uq) + SVPWM → 三相占空比 */

#endif
