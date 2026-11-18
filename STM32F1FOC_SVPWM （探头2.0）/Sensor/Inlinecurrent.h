/**
 * @file    Inlinecurrent.h
 * @brief   相电流采样模块头文件
 *          M1相电流: ADC1注入组, TIM2_TRGO(零矢量中心)硬件触发
 *          采样电阻+运放增益换算, 支持零飘校准
 */

#ifndef  __INLINECURRENT_H
#define  __INLINECURRENT_H

#define ADC_VOLTS_PER_LSB 0.00080586f   /* ADC电压转换系数: 3.3V/4096 */

/* 最近一次注入组原始采样值(0~4095, 供遥测打印原始counts); 触发超时时保持上次值 */
extern uint16_t ADC_IA_Raw;
extern uint16_t ADC_IB_Raw;

/* 电流传感器状态结构体 */
struct Current_Sensor{
	int Sen_Num;        /* 传感器编号: 1=M1 */
	float I_a;          /* A相电流 */
	float I_b;          /* B相电流 */
	float I_c;          /* C相电流 = -(Ia+Ib), 星接无中线KCL计算值 */
	float offset_ia;    /* A相零飘偏移 */
	float offset_ib;    /* B相零飘偏移 */
};

void AD_Init(void);
void DriftOffsets(struct Current_Sensor *Sensor);
void CurrSense_Init(struct Current_Sensor *Sensor);
void GetPhaseCurrent(struct Current_Sensor *Sensor);

#endif
