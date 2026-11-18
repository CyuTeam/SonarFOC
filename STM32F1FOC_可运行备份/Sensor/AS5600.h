/**
 * @file    AS5600.h
 * @brief   AS5600磁编码器模块头文件
 *          通过GPIO模拟I2C读取角度，支持多圈累计和速度计算
 *          传感器结构体保存电机编号、角度、圈数和测速状态
 */

#ifndef __AS5600_H
#define __AS5600_H

/* AS5600传感器状态结构体 */
struct AS5600_Sensor{
	int Mot_num;              /* 电机编号: 0或1 */
	float Angle;              /* 累计角度(含多圈, 单位rad) */
	float velocity;           /* 角速度(rad/s) */
	float full_rotations;     /* 累计完整圈数 */
	float Last_Angle;         /* 上次原始角度(用于检测跨圈) */
	float Last_Vel_ts;        /* 上次测速时间戳(SysTick) */
	float Vel_Last_Angle;     /* 上次测速用角度值 */
	uint32_t Vel_Edge_ts;     /* PLL测速: 上次调用的SysTick时间戳 */
	float PLL_Angle;          /* PLL测速: 角度估计值(0~2π) */
};

void Set_Sensor(int Mot);
void I2C_W_SCL(uint8_t BitValue);
void I2C_W_SDA(uint8_t BitValue);
uint8_t I2C_R_SDA(void);
void MyI2C_Init(void);
void I2C_Start(void);
void I2C_Stop(void);
void I2C_SendByte(uint8_t Byte);
uint8_t I2C_RecviveData(void);
void I2C_SendAck(uint8_t AckBit);
uint8_t I2C_RecviveAck(void);
uint8_t  AS5600_ReadReg(uint8_t RegAddress);
void AS5600_Init(void);
float AS5600_GetRawData(void);
float GetAngle(struct AS5600_Sensor *AS5600);
float GetAngle_NoTrack(struct AS5600_Sensor *AS5600);
float GetVelocity(struct AS5600_Sensor *AS5600_Vel);

void I2C_Scan(void);
void Set_Ang_Sensor(int Mot);
uint16_t AS5600_GetRawDataint(void);

extern uint16_t M0_count;
extern uint16_t M1_count;
#endif
