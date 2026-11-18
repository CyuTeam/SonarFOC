/**
 * @file    AS5600.c
 * @brief   AS5600磁编码器模块实现 —— M1专用(已删除M0通道与测速PLL)
 *          位拆I2C(快速版, 无延时): PB6=SCL, PB7=SDA
 *          仅保留: 原始角度读取 + 单圈角度(极对数换算在DFOC层)
 *          速度信息由上位机对count列差分求得
 */

#include "stm32f10x.h"
#include "AS5600.h"

#define AS5600_ADDRESS        0x6C   /* 7位地址0x36左移1位 */
#define AS5600_RAW_ANGLE_H    0x0C
#define AS5600_RAW_ANGLE_L    0x0D

#define AS5600_SCL_PIN        GPIO_Pin_6    /* PB6 */
#define AS5600_SDA_PIN        GPIO_Pin_7    /* PB7 */

uint16_t M1_count;    /* M1原始角度计数值(0~4095) */

/* ---------- 位拆I2C原语(快速版, 无软件延时) ---------- */

static void I2C_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, AS5600_SCL_PIN, (BitAction)BitValue);
}

static void I2C_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, AS5600_SDA_PIN, (BitAction)BitValue);
}

static uint8_t I2C_R_SDA(void)
{
	return GPIO_ReadInputDataBit(GPIOB, AS5600_SDA_PIN);
}

/* I2C起始信号: SCL高电平期间SDA下降沿 */
static void I2C_Start(void)
{
	I2C_W_SCL(1);
	I2C_W_SDA(1);
	I2C_W_SDA(0);
	I2C_W_SCL(0);
}

/* I2C终止信号: SCL高电平期间SDA上升沿 */
static void I2C_Stop(void)
{
	I2C_W_SDA(0);
	I2C_W_SCL(1);
	I2C_W_SDA(1);
}

/* 发送一个字节: MSB在前, SCL高电平期间从机读取 */
static void I2C_SendByte(uint8_t Byte)
{
	uint8_t i;
	for(i=0;i<8;i++)
	{
		I2C_W_SDA(!!(Byte & (0x80>>i)));
		I2C_W_SCL(1);
		I2C_W_SCL(0);
	}
}

/* 接收一个字节: 释放SDA由从机驱动, MSB在前 */
static uint8_t I2C_RecviveData(void)
{
	uint8_t i, Byte = 0x00;
	I2C_W_SDA(1);
	for(i=0;i<8;i++)
	{
		I2C_W_SCL(1);
		if(I2C_R_SDA() == 1) {Byte |= (0x80 >> i);}
		I2C_W_SCL(0);
	}
	return Byte;
}

/* 发送应答位: 0=ACK, 1=NACK */
static void I2C_SendAck(uint8_t AckBit)
{
	I2C_W_SDA(AckBit);
	I2C_W_SCL(1);
	I2C_W_SCL(0);
}

/* 接收应答位 */
static uint8_t I2C_RecviveAck(void)
{
	uint8_t AckBit;
	I2C_W_SDA(1);
	I2C_W_SCL(1);
	AckBit = I2C_R_SDA();
	I2C_W_SCL(0);
	return AckBit;
}

/* ---------- 对外接口 ---------- */

/* 读取AS5600原始角度(12位, 0~4095), 存入M1_count供遥测
   含变化率毛刺过滤: 位拆I2C偶发错读(实测约1%概率, 特征为高字节乱码
   如0x7Fxx、或低字节整字节读成0xFF), 毛刺angle直接进电角度会产生
   错误方向电压矢量→转矩冲击(低速卡顿元凶之一)。
   判据: 15kHz采样下单周期合法|Δcount|<32(5000rpm也仅5.7c/周期, 6倍裕量),
   超限判废沿用上次有效值; 连续5次超限视为真实大角度跳变(手转/上电吸定
   定位), 强制放行重同步 */
float AS5600_GetRawData(void)
{
	uint8_t Data_L;
	uint8_t Data_H;
	uint16_t Raw_Data = 0;
	static uint16_t last_good = 0;
	static uint8_t primed = 0, reject_cnt = 0;
	int16_t diff;

	/* 定位到原始角度高字节寄存器0x0C */
	I2C_Start();
	I2C_SendByte(AS5600_ADDRESS);
	I2C_RecviveAck();
	I2C_SendByte(AS5600_RAW_ANGLE_H);
	I2C_RecviveAck();

	/* 读高字节(0x0C): 仅保留低7位, bit7为磁铁检测状态标志 */
	I2C_Start();
	I2C_SendByte(AS5600_ADDRESS | 0x01);
	I2C_RecviveAck();
	Data_H = I2C_RecviveData() & 0x7F;
	I2C_RecviveAck();

	/* 读低字节(0x0D) */
	I2C_Start();
	I2C_SendByte(AS5600_ADDRESS | 0x01);
	I2C_RecviveAck();
	Data_L = I2C_RecviveData();
	I2C_SendAck(1);                     /* 非应答, 结束读取 */
	I2C_Stop();

	Raw_Data = (Data_H << 8) | Data_L;

	/* 变化率毛刺过滤: 判据|Δcount|<128按实际采样率3.75kHz标定
	   (原<32按15kHz设计, 实际3.75kHz下会把>1758rpm的真实转速误判为毛刺:
	   静摩擦释放窜动瞬间J极小电机轻松超此转速→count被冻结→5.3ms后强制
	   放行成大跳→速度环测速失真积分被暗杀, 2026-10-22顿挫元凶之一;
	   128@3.75kHz=7000rpm上限, I2C真毛刺(乱码跳±数百)仍能拦住) */
	if (!primed)
	{
		if (Raw_Data <= 4095)                  /* 仅合法量程值可作初值 */
		{
			primed = 1;
			last_good = Raw_Data;
		}
		else
		{
			Raw_Data = 2048;                   /* 初值未建立时坏读: 中点占位 */
		}
	}
	else if (Raw_Data > 4095)
	{
		Raw_Data = last_good;                  /* 12位编码器>4095绝不可能为真, 无条件判废
		                                          (实测毛刺会成串出现, 连续判废触发重同步会放进坏值) */
	}
	else
	{
		diff = (int16_t)Raw_Data - (int16_t)last_good;
		if (diff > 2048)       diff -= 4096;   /* 0/4095回绕折算 */
		else if (diff < -2048) diff += 4096;

		if (diff > -128 && diff < 128)
		{
			last_good = Raw_Data;              /* 合法变化: 接受 */
			reject_cnt = 0;
		}
		else if (++reject_cnt >= 20)
		{
			last_good = Raw_Data;              /* 连续20次超限(1.3ms)=真实大角度跳变, 重同步 */
			reject_cnt = 0;
		}
		else
		{
			Raw_Data = last_good;              /* 判废: 沿用上次有效值 */
		}
	}

	M1_count = Raw_Data;

	return (float)Raw_Data;
}

/* AS5600初始化: PB6/PB7开漏输出并释放总线 */
void AS5600_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_InitStructure.GPIO_Pin = AS5600_SCL_PIN | AS5600_SDA_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&GPIO_InitStructure);

	GPIO_SetBits(GPIOB, AS5600_SCL_PIN | AS5600_SDA_PIN);
}

/* 获取单圈角度(0~2π): 12位原始值 → 弧度, 极对数换算在DFOC电角度函数中 */
float GetAngle_NoTrack(struct AS5600_Sensor *AS5600)
{
	(void)AS5600;   /* M1专用, 通道固定, 结构体仅保留接口兼容 */
	return (AS5600_GetRawData()/4096.0f) * _2PI;
}
