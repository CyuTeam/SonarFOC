/**
 * @file    PID_Control.h
 * @brief   PID控制器模块头文件
 *          包含PID参数结构体定义和PID计算函数声明
 */

#ifndef __PID_CONTROL_H
#define __PID_CONTROL_H

/* PID控制器结构体，保存比例/积分/微分系数及历史状态 */
struct _PID{
	float Kp;                       /* 比例系数 */
	float Ki;                       /* 积分系数 */
	float Kd;                       /* 微分系数 */
	unsigned long Timestamp_Last;   /* 上次计算时间戳(SysTick) */
	float Last_Error;               /* 上次误差值 */
	float Last_intergration;        /* 上次积分累积值 */
	float Last_Output;              /* 上次输出值 */
};

float PID_Controller(struct _PID *pid, float error);
float SpeedPID_Controller(struct _PID *pid, float error);
float AnglePID_Controller(struct _PID *pid, float error);
float  _constrain(float amt, float low, float high);

#endif


