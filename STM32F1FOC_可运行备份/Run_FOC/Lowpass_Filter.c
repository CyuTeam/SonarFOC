/**
 * @file    Lowpass_Filter.c
 * @brief   一阶低通滤波器实现
 *          提供两种滤波方式:
 *          1. Lowpassfilter_sim: 固定系数的简单滤波(主要用于仿真测试)
 *          2. Lowpassfilter: 基于时间常数的自适应一阶低通滤波器,
 *             y[n] = alpha*y[n-1] + (1-alpha)*x[n], alpha = Tf/(Tf+dt)
 *             间隔过大时直接复位(跳过滤波)
 */

#include "stm32f10x.h"
#include "Delay.h"
#include "Serial.h"
#include "math.h"
#include "Lowpass_Filter.h"

#define _2PI       6.28318530718f

/* 简单低通滤波(固定alpha=0.9): 用于仿真和简单滤波场景 */
float y = 0;
float Lowpassfilter_sim(float x)
{
	float out = 0.9*x + 0.1*y;
	y = x;
	return out;
}

/* 一阶低通滤波器: 根据实际时间间隔dt动态计算滤波系数alpha */
float Lowpassfilter(struct LOWPASS *lowpass, float x)
{
    uint32_t Timesamp = SysTick->VAL;

    /* 首次调用: 初始化时间戳并直通初始值 */
    if (lowpass->Last_Timesamp == 0)
    {
        lowpass->Last_Timesamp = Timesamp;
        lowpass->Last_y = x;
        return x;
    }

    float dt = 0.0;

    if(Timesamp < lowpass->Last_Timesamp) dt = (float)(lowpass->Last_Timesamp - Timesamp)/9*1e-6;
    else
        dt = (float)(0xFFFFFF - Timesamp + lowpass->Last_Timesamp)/9*1e-6;

    if(dt<0.0||dt==0) dt = 0.0015f;
    else if(dt>0.005f)
    {
        lowpass->Last_y = x;
        lowpass->Last_Timesamp = Timesamp;
        return x;
    }
    float alpha = lowpass->Tf / (lowpass->Tf + dt);
    float y = alpha * lowpass->Last_y + (1.0f - alpha) * x;

    lowpass->Last_y = y;
    lowpass->Last_Timesamp = Timesamp;

    return y;
}


