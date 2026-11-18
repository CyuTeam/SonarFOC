/**
 * @file    Inlinecurrent.h
 * @brief   相电流采样模块头文件
 *          双电机相电流传感器结构体声明及ADC采样接口
 */

#ifndef  __INLINECURRENT_H
#define  __INLINECURRENT_H

/* 电流传感器状态结构体 */
struct Current_Sensor{
	int Sen_Num;        /* 传感器编号: 0或1 */
	float I_a;          /* A相电流 */
	float I_b;          /* B相电流 */
	float offset_ia;    /* A相零飘偏移 */
	float offset_ib;    /* B相零飘偏移 */
	float current_a;    /* 预留: A相电流 */
	float current_b;    /* 预留: B相电流 */
	float current_c;    /* 预留: C相电流(Ic = -(Ia+Ib)) */
};

void AD_Init(void);
void Set_Cur_Sensor(int Mot_num);
void DriftOffsets(struct Current_Sensor *Sensor);
void CurrSense_Init(struct Current_Sensor *Sensor);
void GetPhaseCurrent(struct Current_Sensor *Sensor);


#endif

