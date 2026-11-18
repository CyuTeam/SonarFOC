/**
 * @file    Lowpass_Filter.h
 * @brief   低通滤波器模块头文件
 *          提供一阶低通滤波器，用于电流和速度信号的平滑滤波
 */

#ifndef __LOWPASS_FILTER_H
#define __LOWPASS_FILTER_H

/* 低通滤波器结构体，保存滤波时间常数和历史状态 */
struct LOWPASS{
	float Tf;               /* 滤波时间常数 */
	float Last_Timesamp;    /* 上次采样时间戳(SysTick) */
	float Last_y;           /* 上次滤波输出值 */
};

/* 简单低通滤波(固定系数，用于仿真) */
float Lowpassfilter_sim(float x);
/* 一阶低通滤波器，根据时间常数Tf和实际时间间隔dt动态计算alpha */
float Lowpassfilter(struct LOWPASS *lowpass, float x);



#endif


