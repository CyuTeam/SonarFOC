/**
 * @file    DFOC.h
 * @brief   双电机FOC(磁场定向控制)主控模块头文件
 *          包含电机结构体定义、FOC核心函数声明、三环控制接口
 */

#ifndef __DFOC_H
#define __DFOC_H

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pwm.h"
#include "AS5600.h"
#include "Delay.h"
#include "Serial.h"
#include "Lowpass_Filter.h"
#include "PID_Control.h"
#include "Inlinecurrent.h"

/* 电机状态结构体，保存每台电机的电压和占空比信息 */
struct Motor_{
	int Mot_num;    /* 电机编号: 0或1 */
	float Ua;       /* A相电压 */
	float Ub;       /* B相电压 */
	float Uc;       /* C相电压 */
	float Ubeta;    /* beta轴电压 */
	float Ualpha;   /* alpha轴电压 */
	float dc_a;     /* A相占空比 */
	float dc_b;     /* B相占空比 */
	float dc_c;     /* C相占空比 */
};

/* 双电机实例(定义在DFOC.c) */
extern struct Motor_ M0;
extern struct Motor_ M1;

/* 低通滤波器: {Tf时间常数} */
extern struct LOWPASS M0_CUR_Filter ;  /* 电机0电流滤波器 Tf */
extern struct LOWPASS M0_VEL_Filter ;
extern struct LOWPASS M1_CUR_Filter ;  /* 电机1电流滤波器 Tf */
extern struct LOWPASS M1_VEL_Filter ;

extern struct _PID M0_VEL_PID ;
extern struct _PID M0_CUR_PID ;
extern struct _PID M1_VEL_PID ;
extern struct _PID M1_CUR_PID ;

extern float M0_Iq_raw;    /* 电机0原始Iq电流(未滤波), 正比于扭矩 */
extern float M1_Iq_raw;    /* 电机1原始Iq电流(未滤波), 正比于扭矩 */
extern float M0_Uq;        /* 电机0电流环输出电压(调试观测) */
extern float M1_Uq;        /* 电机1电流环输出电压(调试观测) */
extern struct AS5600_Sensor Angle_Sensor0;  /* 编码器实例(调试观测: 内部速度估计) */
extern struct AS5600_Sensor Angle_Sensor1;

void Motor_en(void);
float constrain(float amt, float low, float high);
void SetPwm(int Mot_num, float Ua, float Ub, float Uc);
float normalizeAngle(float angle);
void SetPhaseVoltage(struct Motor_ *Motor, float Uq, float angle_el);
float cal_Iq_Id(float current_a,float current_b,float angle_el);
void Check_Sensor(void);
void FOC_Init(float power);
float M0_electricAngle(void);
float M1_electricAngle(void);
void M0_Set_Velocity(float Target);
void M0_Set_CurTorque(float Target);
void M1_Set_Velocity(float Target);
void M1_Set_CurTorque(float Target);
void M0_Set_Velocity_Angle(float target);
void M1_Set_Velocity_Angle(float Target);
void DataPrint(void);

#endif


