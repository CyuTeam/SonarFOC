/**
 * @file    PID_Control.c
 * @brief   PID控制器实现
 *          P(比例) + I(积分,Tustin离散) + D(微分) 三项并联,
 *          带输出限幅，时间步长由SysTick计时器自动计算
 */

#include "stm32f10x.h"
#include "Delay.h"
#include "Serial.h"
#include "PID_Control.h"

/* 双环限幅分离: 速度环输出是电流指令(A), 电流环输出是电压(V), 量纲不同不能共用!
   VEL: 不超电流传感器±3.3A量程; CUR: 24V母线SPWM相电压上限=24/2=12V */
#define  VEL_OUT_LIMIT    3.0f
#define  CUR_OUT_LIMIT    12.0f
#define  Output_ramp      10000    /* 输出斜坡(预留) */

/* 通用限幅函数: 将amt限制在[low, high]范围内 */
float  _constrain(float amt, float low, float high)
{
	return ((amt<low)?(low):((amt)>(high)?(high):(amt)));
}

/* 速度环PID控制器: Tustin积分 + 微分，输出限幅±VEL_OUT_LIMIT(电流指令, A) */
float SpeedPID_Controller(struct _PID *pid, float error)
{
    uint32_t Timestamp = SysTick->VAL;

    /* 首次调用: 初始化时间戳和误差，仅输出P项，避免微分冲击 */
    if (pid->Timestamp_Last == 0)
    {
        pid->Timestamp_Last = Timestamp;
        pid->Last_Error = error;
        pid->Last_intergration = 0;
        pid->Last_Output = _constrain(pid->Kp * error, -VEL_OUT_LIMIT, VEL_OUT_LIMIT);
        return pid->Last_Output;
    }

    float Ts = 0.0;
    if (Timestamp < pid->Timestamp_Last)
        Ts = (float)(pid->Timestamp_Last - Timestamp) / 9 * 1e-6;
    else
        Ts = (0xFFFFFF - Timestamp + pid->Timestamp_Last) / 9 * 1e-6;

    if (Ts <= 0 || Ts > 0.05f) Ts = 0.001;

    float proportion = pid->Kp * error;

    float intergration = pid->Last_intergration + pid->Ki * 0.5f * Ts * error;
    intergration = _constrain(intergration, -VEL_OUT_LIMIT, VEL_OUT_LIMIT);
    float differential = pid->Kd * (error - pid->Last_Error) / Ts;

    float Output = proportion + intergration + differential;
    Output = _constrain(Output, -VEL_OUT_LIMIT, VEL_OUT_LIMIT);
    pid->Last_Error = error;
    pid->Last_intergration = intergration;
    pid->Last_Output = Output;
    pid->Timestamp_Last = Timestamp;

    return Output;
}

/* 电流环PID控制器: Tustin积分 + 微分，输出限幅±CUR_OUT_LIMIT(电压, V) */
float PID_Controller(struct _PID *pid, float error)
{
    uint32_t Timestamp = SysTick->VAL;

    /* 首次调用: 初始化时间戳和误差，仅输出P项，避免微分冲击 */
    if (pid->Timestamp_Last == 0)
    {
        pid->Timestamp_Last = Timestamp;
        pid->Last_Error = error;
        pid->Last_intergration = 0;
        pid->Last_Output = _constrain(pid->Kp * error, -CUR_OUT_LIMIT, CUR_OUT_LIMIT);
        return pid->Last_Output;
    }

    float Ts = 0.0;
    if (Timestamp < pid->Timestamp_Last)
        Ts = (float)(pid->Timestamp_Last - Timestamp) / 9 * 1e-6;
    else
        Ts = (0xFFFFFF - Timestamp + pid->Timestamp_Last) / 9 * 1e-6;

    if (Ts <= 0 || Ts > 0.05f) Ts = 0.001;

    float proportion = pid->Kp * error;

    float intergration = pid->Last_intergration + pid->Ki * 0.5f * Ts * error;
    intergration = _constrain(intergration, -CUR_OUT_LIMIT, CUR_OUT_LIMIT);
    float differential = pid->Kd * (error - pid->Last_Error) / Ts;

    float Output = proportion + intergration + differential;
    Output = _constrain(Output, -CUR_OUT_LIMIT, CUR_OUT_LIMIT);
    pid->Last_Error = error;
    pid->Last_intergration = intergration;
    pid->Last_Output = Output;
    pid->Timestamp_Last = Timestamp;

    return Output;
}

/* 角度环PID控制器: Tustin积分 + 微分，输出限幅±3(速度指令) */
float AnglePID_Controller(struct _PID *pid, float error)
{
    uint32_t Timestamp = SysTick->VAL;

    /* 首次调用: 初始化时间戳和误差，仅输出P项，避免微分冲击 */
    if (pid->Timestamp_Last == 0)
    {
        pid->Timestamp_Last = Timestamp;
        pid->Last_Error = error;
        pid->Last_intergration = 0;
        pid->Last_Output = _constrain(pid->Kp * error, -3, 3);
        return pid->Last_Output;
    }

    float Ts = 0.0;
    if (Timestamp < pid->Timestamp_Last)
        Ts = (float)(pid->Timestamp_Last - Timestamp) / 9 * 1e-6;
    else
        Ts = (0xFFFFFF - Timestamp + pid->Timestamp_Last) / 9 * 1e-6;

    if (Ts <= 0 || Ts > 0.05f) Ts = 0.001;

    float proportion = pid->Kp * error;

    float intergration = pid->Last_intergration + pid->Ki * 0.5f * Ts * error;
    intergration = _constrain(intergration, -0.05, 0.05);
    float differential = pid->Kd * (error - pid->Last_Error) / Ts;

    float Output = proportion + intergration + differential;
    Output = _constrain(Output, -0.5, 0.5);
    pid->Last_Error = error;
    pid->Last_intergration = intergration;
    pid->Last_Output = Output;
    pid->Timestamp_Last = Timestamp;

    return Output;
}
