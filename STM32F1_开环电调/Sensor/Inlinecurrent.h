/**
 * @file    Inlinecurrent.h
 * @brief   相电流采样模块头文件
 *          M1相电流: ADC1注入组, TIM2_TRGO(零矢量中心)硬件触发
 *          采样电阻+运放增益换算, 支持零飘校准
 */

#ifndef  __INLINECURRENT_H
#define  __INLINECURRENT_H

/* 电流传感器状态结构体 */
struct Current_Sensor{
	int Sen_Num;        /* 传感器编号: 1=M1 */
	float I_a;          /* A相电流 */
	float I_b;          /* B相电流 */
	float offset_ia;    /* A相零飘偏移 */
	float offset_ib;    /* B相零飘偏移 */
};

void AD_Init(void);
void DriftOffsets(struct Current_Sensor *Sensor);
void CurrSense_Init(struct Current_Sensor *Sensor);
void GetPhaseCurrent(struct Current_Sensor *Sensor);

#endif
