/**
 * @file    DFOC.h
 * @brief   M1双电流环FOC主控模块头文件
 *          扇区法SVPWM调制, 电角度 = 编码器×极对数×方向−零偏
 *          双电流环: Iq环(命令电流)→Uq, Id环(目标0)→Vd, 进逆Park
 *          PI增益教科书式零极点对消整定: Kp=L·ωc, Ki=R·ωc,
 *          R/L/ωc在main.c集中定义, CurrentLoop_Init自动算增益(换电机只改main.c)
 */

#ifndef __DFOC_H
#define __DFOC_H

#include <math.h>
#include <stdlib.h>
#include "pwm.h"
#include "AS5600.h"
#include "Delay.h"
#include "Serial.h"
#include "Inlinecurrent.h"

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

/* Id闭环PI控制器(目标Id=0, 输出Vd); Kp/Ki可在调试器实时修改 */
struct PI_S{
	float Kp;            /* 比例增益 */
	float Ki;            /* 积分增益 */
	float integ;         /* 积分累加值(V) */
	float out_max;       /* 输出限幅(V) */
	uint32_t ts_last;    /* 上次调用SysTick时间戳(9MHz) */
	uint8_t  primed;     /* 首次调用标志 */
	float i_err_lim;     /* 积分误差钳位(0=不钳, 电流环留0); 速度环设±25rpm:
	                        11-16实测窜动过冲err到-100rpm把积分灌成-0.23A→命令翻正成
	                        刹车→复冻→kick反复踹的恶性环; 钳位后P全权拦暂态, 窜完命令
	                        回FF位=滚动摩擦, 电机不停;
	                        !!11-27试过"条件积分冻结"(超带整步不进不出)已回退: 超速侧
	                        不退绕会把平衡点锁死在目标上方(台架5rpm锁16rpm), 见DFOC.c */
};

extern struct Motor_ M1;                        /* M1实例(定义在DFOC.c) */
extern float UQ_LIMIT_BENCH;                    /* 台架电压天花板(V), 用作双电流环输出限幅 */
extern float IQ_LIMIT_BENCH;                    /* 台架Iq命令限幅(A), 在电流采样量程内 */
extern float M1_Iq_raw;                         /* M1原始Iq电流(遥测, 由主循环填充) */
extern float M1_Id_raw;                         /* M1原始Id电流(遥测) */
extern float M1_Uq;                             /* M1当前输出Uq(V, Iq环输出, 遥测) */
extern float M1_Vd;                             /* M1当前输出Vd(V, Id环输出, 遥测) */
extern struct PI_S M1_ID_PI;                    /* Id→0 闭环PI */
extern struct PI_S M1_IQ_PI;                    /* Iq命令闭环PI */
extern struct PI_S M1_SPD_PI;                   /* 速度→Iq命令级联闭环PI */
extern float M1_Spd_rpm;                        /* M1机械转速rpm(α-β观测器估计, 遥测) */
extern float M1_Spd_IqCmd;                      /* 速度环输出Iq命令(A, 遥测) */
extern float M1_FF_Learned;                     /* 摩擦自学习表当前档学习值A(0=空表回退常数FF) */
extern float M1_Kick_Amp;                       /* 起动助攻kick当前叠加量A(速度环内更新) */
extern uint8_t M1_Fric_En;                      /* 摩擦包总开关(串口F命令): 1=学习+查表+kick(默认), 0=回退原版对照 */
extern float M1_FF_Ang;                         /* 角度纹波前馈当前bin应用值A(遥测) */
extern uint8_t M1_FF_Ang_En;                    /* 纹波前馈总开关(串口W命令): 1=学习+应用(默认), 0=冻结+旁路纯PI+FF对照 */
extern volatile uint8_t M1_Fric_ID_Req;         /* fi请求: USART1 ISR置1(开环摩擦自辨识), 主循环M1_Fric_ID_Service消费 */
extern float M1_RS;                             /* M1相电阻Ω(定义在main.c参数区) */
extern float M1_LS;                             /* M1相电感H(同上) */
extern float M1_CUR_BW;                         /* 电流环带宽rad/s(同上) */
extern float M1_SPD_KP;                         /* 速度环Kp A/rpm(同上, 现场整定) */
extern float M1_SPD_KI;                         /* 速度环Ki A/(rpm·s)(同上) */
extern float M1_SPD_TF;                         /* (退役12-15)旧测速LPF时间常数s: 测速已改α-β观测器, 不参与速度环 */
extern struct AS5600_Sensor Angle_Sensor1;      /* M1编码器实例 */
extern struct Current_Sensor Current_Sensor1;   /* M1电流传感器实例 */

extern uint8_t M1_DRV_Fault;                     /* 1=DRV故障互锁中(PC14 nFAULT, 遥测) */
extern uint8_t M1_Skip_Cal;                      /* 1=跳过开机零位校准(MODE4开环用, main.c置位) */
void Motor_en(void);
void DRV_Fault_Init(void);                       /* DRV nFAULT脚初始化(PC14上拉输入) */
float constrain(float amt, float low, float high);
float normalizeAngle(float angle);
float UQ_Limit(void);                           /* SVPWM线性区上限 = Vbus/√3 */
void SetPhaseVoltage(float Ud, float Uq, float angle_el); /* 逆Park(Ud,Uq) + SVPWM → 三相占空比 */
void cal_IdIq(float current_a, float current_b, float angle_el, float *p_id, float *p_iq);
void CurrentLoop_Init(void);                    /* 按R/L/ωc教科书式计算双电流环PI增益 */
float M1_IdLoop(void);                          /* Id→0闭环一步, 返回Vd(输入M1_Id_raw) */
float M1_IqLoop(float iq_ref);                  /* Iq闭环一步, 返回Uq(输入M1_Iq_raw) */
float M1_SpdLoop(float spd_ref_rpm);            /* 速度闭环一步, 返回Iq命令(输入目标rpm, 每控制拍执行) */
void SpeedLoop_Init(void);                      /* 按main.c参数设定速度环PI(输出限幅=Iq限幅) */
void M1_Fric_ID_Service(void);                  /* 开环摩擦自辨识: 4档(5/10/15/20rpm)×双向拖动测摩擦写RAM表(阻塞~15s) */
uint8_t M1_Fric_AutoID_Hook(float spd_target);  /* 命令档自动辨识: 表空档首次命令→单点拖测~2s→热交接闭环(1=刚做过, 主循环跳斜坡) */
void Check_Sensor(void);                        /* 三点对齐校准(默认5V对齐电压) */
float Check_Sensor_Uq(float uq_align);          /* 同上, 对齐电压可配; 返回三点环形互差deg(gt设门用, 12-12) */
void FOC_Init(float power);
float M1_electricAngle(void);

#endif
