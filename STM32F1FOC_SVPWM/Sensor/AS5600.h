/**
 * @file    AS5600.h
 * @brief   AS5600磁编码器模块头文件
 *          M1编码器: GPIO模拟I2C(PB6=SCL/PB7=SDA)读取12位原始角度
 */

#ifndef __AS5600_H
#define __AS5600_H

#include "stm32f10x.h"

#define _2PI     6.28318530718f

/* AS5600传感器状态结构体 */
struct AS5600_Sensor{
	int Mot_num;              /* 电机编号: 1=M1 */
	float Angle;              /* 单圈角度(rad, 0~2π) */
};

void AS5600_Init(void);
float AS5600_GetRawData(void);
float GetAngle_NoTrack(struct AS5600_Sensor *AS5600);

extern uint16_t M1_count;    /* M1原始角度计数值(0~4095), 供遥测 */

#endif
