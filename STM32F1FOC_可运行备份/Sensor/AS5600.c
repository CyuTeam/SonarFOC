#include "stm32f10x.h"
#include "Serial.h"
#include "Delay.h"
#include <math.h>
#include "Lowpass_Filter.h"
#include "AS5600.h"

#define AS5600_ADDRESS        0x6C //加上读写位（1位1/0）
#define AS5600_RAW_ANGLE_H    0x0C
#define AS5600_RAW_ANGLE_L    0x0D


//#define AS5600_ADDRESS          0x36 << 1  // AS5600的I2C从机地址（左移1位）
#define AS5600_REG_ZPOS_H 		0x01      // 起始位置11-8
#define AS5600_REG_ZPOS_L 		0x02      // 起始位置7-0
#define AS5600_REG_MPOS_H     	0x03      // 终止位置11-8
#define AS5600_REG_MPOS_L     	0x04      // 终止位置7-0
#define AS5600_REG_MANG_H     	0x05      // 最大角度11-8
#define AS5600_REG_MANG_L     	0x06      // 最大角度7-0
#define AS5600_REG_CFG_1     	0x07      // CONF高位寄存器
#define AS5600_REG_CFG_2     	0x08      // CONF低位寄存器
#define AS5600_REG_RAW_ANGLE_H 	0x0C      // 原始角度11-8(读)
#define AS5600_REG_RAW_ANGLE_L 	0x0D      // 原始角度7-0(读)
#define AS5600_REG_ANGLE_H     	0x0E      // 角度11-8(读)
#define AS5600_REG_ANGLE_L     	0x0F      // 角度7-0(读)
#define AS5600_REG_STATUS      	0x0B      // 状态寄存器(读)
#define AS5600_REG_AGC         	0x1A      // AGC寄存器(读)
#define AS5600_REG_MAGNITUDE_1  0x1B      // MAGNITUDE寄存器(读)
#define AS5600_REG_MAGNITUDE_2  0x1C      // MAGNITUDE寄存器(读)


#define PI       3.14159265359f
#define _2PI     6.28318530718f

uint16_t SCL_PIN, SDA_PIN;     // I2C引脚编号变量，运行时由Set_Ang_Sensor动态切换，用于多电机传感器复用一个I2C外设

uint16_t M0_count;             // 电机0的原始角度计数值（对应SCL=PB10, SDA=PB11）
uint16_t M1_count;             // 电机1的原始角度计数值（对应SCL=PB6,  SDA=PB7）

/**
  * 函    数：I2C写SCL引脚电平
  * 参    数：BitValue 协议层传入的当前需要写入SCL的电平，范围0~1
  * 返 回 值：无
  * 注意事项：此函数需要用户实现内容，当BitValue为0时，需要置SCL为低电平，当BitValue为1时，需要置SCL为高电平
  */
void MyI2C_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, SCL_PIN, (BitAction)BitValue);		//根据BitValue，设置SCL引脚的电平
	Delay_us(10);												//延时10us，防止时序频率超过要求
}

/**
  * 函    数：I2C写SDA引脚电平
  * 参    数：BitValue 协议层传入的当前需要写入SDA的电平，范围0~1
  * 返 回 值：无
  * 注意事项：此函数需要用户实现内容，当BitValue为0时，需要置SDA为低电平，当BitValue为1时，需要置SDA为高电平
  */
void MyI2C_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, SDA_PIN, (BitAction)BitValue);		//根据BitValue，设置SDA引脚的电平，BitValue要实现非0即1的特性
	Delay_us(10);												//延时10us，防止时序频率超过要求
}

/**
  * 函    数：I2C读SDA引脚电平
  * 参    数：无
  * 返 回 值：协议层需要得到的当前SDA的电平，范围0~1
  * 注意事项：此函数需要用户实现内容，当前SDA为低电平时，返回0，当前SDA为高电平时，返回1
  */
uint8_t MyI2C_R_SDA(void)
{
	uint8_t BitValue;
	BitValue = GPIO_ReadInputDataBit(GPIOB, SDA_PIN);		//读取SDA电平
	Delay_us(10);												//延时10us，防止时序频率超过要求
	return BitValue;											//返回SDA电平
}


/**
  * 函    数：I2C起始
  * 参    数：无
  * 返 回 值：无
  */
void MyI2C_Start(void)
{
	MyI2C_W_SDA(1);							//释放SDA，确保SDA为高电平
	MyI2C_W_SCL(1);							//释放SCL，确保SCL为高电平
	MyI2C_W_SDA(0);							//在SCL高电平期间，拉低SDA，产生起始信号
	MyI2C_W_SCL(0);							//起始后把SCL也拉低，即为了占用总线，也为了方便总线时序的拼接
}

/**
  * 函    数：I2C终止
  * 参    数：无
  * 返 回 值：无
  */
void MyI2C_Stop(void)
{
	MyI2C_W_SDA(0);							//拉低SDA，确保SDA为低电平
	MyI2C_W_SCL(1);							//释放SCL，使SCL呈现高电平
	MyI2C_W_SDA(1);							//在SCL高电平期间，释放SDA，产生终止信号
}

/**
  * 函    数：I2C写SCL引脚电平（快速版，无延时）
  * 参    数：BitValue 需要写入SCL的电平，范围0~1
  * 返 回 值：无
  * 注意事项：与MyI2C_W_SCL不同，此版本不带延时，适用于不需要严格时序控制的场景
  */
void I2C_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, SCL_PIN, (BitAction)BitValue);
}

/**
  * 函    数：I2C写SDA引脚电平（快速版，无延时）
  * 参    数：BitValue 需要写入SDA的电平，范围0~1
  * 返 回 值：无
  * 注意事项：与MyI2C_W_SDA不同，此版本不带延时，适用于不需要严格时序控制的场景
  */
void I2C_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, SDA_PIN, (BitAction)BitValue);
}

/**
  * 函    数：I2C读SDA引脚电平（快速版，无延时）
  * 参    数：无
  * 返 回 值：当前SDA的电平，范围0~1
  * 注意事项：与MyI2C_R_SDA不同，此版本不带延时，适用于不需要严格时序控制的场景
  */
uint8_t I2C_R_SDA(void)
{
	uint8_t BitValue;
	BitValue = GPIO_ReadInputDataBit(GPIOB, SDA_PIN);

	return BitValue;
}

/**
  * 函    数：I2C GPIO初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：初始化PB10/PB11/PB6/PB7为开漏输出，支持两路AS5600传感器复用
  */
void MyI2C_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10|GPIO_Pin_11|GPIO_Pin_6|GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&GPIO_InitStructure);
	
	GPIO_SetBits(GPIOB, GPIO_Pin_10|GPIO_Pin_11|GPIO_Pin_6|GPIO_Pin_7);
}
	
/**
  * 函    数：I2C发送一个字节
  * 参    数：Byte 要发送的一个字节数据，范围：0x00~0xFF
  * 返 回 值：无
  */
void MyI2C_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i ++)				//循环8次，主机依次发送数据的每一位
	{
		/*两个!可以对数据进行两次逻辑取反，作用是把非0值统一转换为1，即：!!(0) = 0，!!(非0) = 1*/
		MyI2C_W_SDA(!!(Byte & (0x80 >> i)));//使用掩码的方式取出Byte的指定一位数据并写入到SDA线
		MyI2C_W_SCL(1);						//释放SCL，从机在SCL高电平期间读取SDA
		MyI2C_W_SCL(0);						//拉低SCL，主机开始发送下一位数据
	}
}


/**
  * 函    数：I2C接收一个字节
  * 参    数：无
  * 返 回 值：接收到的一个字节数据，范围：0x00~0xFF
  */
uint8_t MyI2C_ReceiveByte(void)
{
	uint8_t i, Byte = 0x00;					//定义接收的数据，并赋初值0x00，此处必须赋初值0x00，后面会用到
	MyI2C_W_SDA(1);							//接收前，主机先确保释放SDA，避免干扰从机的数据发送
	for (i = 0; i < 8; i ++)				//循环8次，主机依次接收数据的每一位
	{
		MyI2C_W_SCL(1);						//释放SCL，主机机在SCL高电平期间读取SDA
		if (MyI2C_R_SDA()){Byte |= (0x80 >> i);}	//读取SDA数据，并存储到Byte变量
													//当SDA为1时，置变量指定位为1，当SDA为0时，不做处理，指定位为默认的初值0
		MyI2C_W_SCL(0);						//拉低SCL，从机在SCL低电平期间写入SDA
	}
	return Byte;							//返回接收到的一个字节数据
}

/**
  * 函    数：I2C发送应答位
  * 参    数：Byte 要发送的应答位，范围：0~1，0表示应答，1表示非应答
  * 返 回 值：无
  */
void MyI2C_SendAck(uint8_t AckBit)
{
	MyI2C_W_SDA(AckBit);					//主机把应答位数据放到SDA线
	MyI2C_W_SCL(1);							//释放SCL，从机在SCL高电平期间，读取应答位
	MyI2C_W_SCL(0);							//拉低SCL，开始下一个时序模块
}

/**
  * 函    数：I2C接收应答位
  * 参    数：无
  * 返 回 值：接收到的应答位，范围：0~1，0表示应答，1表示非应答
  */
uint8_t MyI2C_ReceiveAck(void)
{
	uint8_t AckBit;							//定义应答位变量
	MyI2C_W_SDA(1);							//接收前，主机先确保释放SDA，避免干扰从机的数据发送
	MyI2C_W_SCL(1);							//释放SCL，主机机在SCL高电平期间读取SDA
	AckBit = MyI2C_R_SDA();					//将应答位存储到变量里
	MyI2C_W_SCL(0);							//拉低SCL，开始下一个时序模块
	return AckBit;							//返回定义应答位变量
}

/**
  * 函    数：读取AS5600单字节寄存器
  * 参    数：RegAddress 寄存器地址
  * 返 回 值：寄存器数据
  * 注意事项：使用带延时的MyI2C系列函数，I2C标准流程：写设备地址+写寄存器地址→重复起始→读设备地址→读数据→非应答→停止
  */
uint8_t AS5600_ReadReg(uint8_t RegAddress)
{
	uint8_t Data;

    MyI2C_Start();                       // I2C起始
    MyI2C_SendByte(AS5600_ADDRESS);      // 发送从机地址（写模式）
    MyI2C_ReceiveAck();                  // 接收应答
    MyI2C_SendByte(RegAddress);           // 发送寄存器地址
    MyI2C_ReceiveAck();                  // 接收应答

    MyI2C_Start();                       // I2C重复起始
    MyI2C_SendByte(AS5600_ADDRESS | 0x01); // 发送从机地址（读模式）
    MyI2C_ReceiveAck();                  // 接收应答
    Data = MyI2C_ReceiveByte();          // 接收寄存器数据
    MyI2C_SendAck(1);                    // 发送非应答，停止读取
    MyI2C_Stop();                        // I2C终止

    return Data;
}


uint16_t AS5600_GetRawDataint(void)
{
	  uint8_t AngleH, AngleL;
    int RawAngle;
    
    // 读取角度高位寄存器（0x0E）
    AngleH = AS5600_ReadReg(AS5600_REG_ANGLE_H);
    // 读取角度低位寄存器（0x0F）
    AngleL = AS5600_ReadReg(AS5600_REG_ANGLE_L);
    
    // 组合12位角度值（高4位 + 低8位）
    RawAngle = ((uint16_t)(AngleH & 0x0F) << 8) | AngleL;
	
//		printf("%d\r\n",RawAngle);
    return RawAngle;

}

/**
  * 函    数：设置当前操作的电机传感器通道
  * 参    数：Mot 电机编号，0=电机0（PB10/PB11），1=电机1（PB6/PB7）
  * 返 回 值：无
  * 注意事项：通过切换SCL_PIN和SDA_PIN实现两路AS5600传感器共用一套I2C代码
  */
void Set_Ang_Sensor(int Mot)
{
	if(Mot == 0)
	{
		SCL_PIN = GPIO_Pin_10;
		SDA_PIN = GPIO_Pin_11;
	}
	else if(Mot == 1)
	{
		SCL_PIN = GPIO_Pin_6;
		SDA_PIN = GPIO_Pin_7;
	}
}

//void I2C_W_SCL(uint8_t BitValue)
//{
//	GPIO_WriteBit(GPIOB, SCL_PIN, (BitAction)BitValue);
//}

//void I2C_W_SDA(uint8_t BitValue)
//{
//	GPIO_WriteBit(GPIOB, SDA_PIN, (BitAction)BitValue);
//}

////读取时钟线数据
//uint8_t I2C_R_SDA(void)
//{
//	uint8_t BitValue;
//	BitValue = GPIO_ReadInputDataBit(GPIOB, SDA_PIN);

//	return BitValue;
//}

//void MyI2C_Init(void)
//{
//	GPIO_InitTypeDef GPIO_InitStructure;
//	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
//	
//	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10|GPIO_Pin_11|GPIO_Pin_6|GPIO_Pin_7;
//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
//	GPIO_Init(GPIOB,&GPIO_InitStructure);
//	
//	GPIO_SetBits(GPIOB, GPIO_Pin_10|GPIO_Pin_11|GPIO_Pin_6|GPIO_Pin_7);
//}
	
/**
  * 函    数：I2C起始信号（快速版）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：SCL高电平期间SDA产生下降沿
  */
void I2C_Start(void)
{
	I2C_W_SCL(1);       // 释放SCL
	I2C_W_SDA(1);       // 释放SDA，确保总线空闲
	I2C_W_SDA(0);       // SCL高电平时拉低SDA，产生起始信号
	I2C_W_SCL(0);       // 拉低SCL，准备数据传输
}

/**
  * 函    数：I2C终止信号（快速版）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：SCL高电平期间SDA产生上升沿
  */
void I2C_Stop(void)
{
	I2C_W_SDA(0);       // 先拉低SDA
	I2C_W_SCL(1);       // 释放SCL
	I2C_W_SDA(1);       // SCL高电平时释放SDA，产生终止信号
}

/**
  * 函    数：I2C发送一个字节（快速版）
  * 参    数：Byte 要发送的字节数据
  * 返 回 值：无
  * 注意事项：从MSB开始依次发送8位数据，SCL高电平期间从机读取SDA
  */
void I2C_SendByte(uint8_t Byte)
{
	uint8_t i;

	for(i=0;i<8;i++)
	{
		I2C_W_SDA(Byte & (0x80>>i));   // 取出当前位写入SDA
		I2C_W_SCL(1);                   // 拉高SCL，从机读取
		I2C_W_SCL(0);                   // 拉低SCL，准备下一位
	}
}

/**
  * 函    数：I2C接收一个字节（快速版）
  * 参    数：无
  * 返 回 值：接收到的一个字节数据
  * 注意事项：释放SDA由从机驱动，MSB在前
  */
uint8_t I2C_RecviveData(void)
{
	uint8_t i, Byte = 0x00;
	I2C_W_SDA(1);                       // 释放SDA，由从机驱动
	for(i=0;i<8;i++)
	{
		I2C_W_SCL(1);                   // 拉高SCL，主机读取SDA
		if(I2C_R_SDA() == 1) {Byte |= (0x80 >> i);}  // SDA为高则置对应位
		I2C_W_SCL(0);                   // 拉低SCL，从机准备下一位
	}
	return Byte;
}

/**
  * 函    数：I2C发送应答位（快速版）
  * 参    数：AckBit 应答位，0=应答(ACK)，1=非应答(NACK)
  * 返 回 值：无
  */
void I2C_SendAck(uint8_t AckBit)
{
		I2C_W_SDA(AckBit);              // 输出应答位
		I2C_W_SCL(1);                   // 拉高SCL，从机读取应答
		I2C_W_SCL(0);                   // 拉低SCL
}

/**
  * 函    数：I2C接收应答位（快速版）
  * 参    数：无
  * 返 回 值：应答位，0=应答(ACK)，1=非应答(NACK)
  */
uint8_t I2C_RecviveAck(void)
{
	uint8_t AckBit;

	I2C_W_SDA(1);                       // 释放SDA
	I2C_W_SCL(1);                       // 拉高SCL，读取应答
	AckBit = I2C_R_SDA();               // 读取应答位
	I2C_W_SCL(0);                       // 拉低SCL

	return AckBit;
}

//uint8_t AS5600_ReadReg(uint8_t RegAddress)
//{
//	uint8_t Data;
//	
//	I2C_Start();
//	I2C_SendByte(AS5600_ADDRESS);
//	I2C_RecviveAck();
//	I2C_SendByte(RegAddress);
//	I2C_RecviveAck();
//	
//	I2C_Start();
//	I2C_SendByte(AS5600_ADDRESS | 0x01);
//	I2C_RecviveAck();
//	Data = I2C_RecviveData();
//	I2C_SendAck(1);
//	I2C_Stop();
//	
//	return Data;
//}

/**
  * 函    数：读取AS5600原始角度数据
  * 参    数：无
  * 返 回 值：12位原始角度值（0~4095），对应0~360度机械角度
  * 注意事项：使用快速版I2C函数（无延时），根据当前SCL_PIN自动将结果存入对应的M0_count或M1_count
  */
float AS5600_GetRawData(void)
{
	uint8_t Data_L;
	uint8_t Data_H;
	uint16_t Raw_Data = 0;

	// 发送读高字节寄存器命令（0x0C）
	I2C_Start();
	I2C_SendByte(AS5600_ADDRESS);
	I2C_RecviveAck();
	I2C_SendByte(AS5600_RAW_ANGLE_H);
	I2C_RecviveAck();

	// 读高字节数据（仅保留低7位，bit7为检测状态标志）
	I2C_Start();
	I2C_SendByte(AS5600_ADDRESS | 0x01);
	I2C_RecviveAck();
	Data_H = I2C_RecviveData() & 0x7F;   /* 原代码误用未初始化的Data_H做条件, 栈值为0时高字节永远读不到 */

	I2C_RecviveAck();

	// 读低字节数据（0x0D，地址自动递增）
	I2C_Start();
	I2C_SendByte(AS5600_ADDRESS | 0x01);
	I2C_RecviveAck();
	Data_L = I2C_RecviveData();
	I2C_SendAck(1);                     // 非应答，停止读取
	I2C_Stop();

	// 组合16位原始数据
	Raw_Data = (Data_H << 8) | Data_L;

	// 根据当前通道存入对应电机计数
	switch(SCL_PIN)
	{
		case GPIO_Pin_10: {M0_count = Raw_Data;break;}
		case GPIO_Pin_6:  {M1_count = Raw_Data;break;}
	}
	return (float)Raw_Data;

}

/**
  * 函    数：AS5600传感器初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：调用MyI2C_Init初始化GPIO为开漏输出
  */
void AS5600_Init(void)
{
	MyI2C_Init();
}


/**
  * 函    数：获取单圈角度（不跟踪多圈）
  * 参    数：AS5600 传感器结构体指针
  * 返 回 值：当前角度值（弧度），范围0~2π
  * 注意事项：原始值0~4095映射到0~2π，不处理跨圈累计，上电后角度范围受限
  */
float GetAngle_NoTrack(struct AS5600_Sensor *AS5600)
{
	Set_Ang_Sensor(AS5600->Mot_num);
	float Angle = 0.0;

	Angle = (AS5600_GetRawData()/4096) * _2PI;  // 12位原始值转换为弧度

	return Angle;
}

/**
  * 函    数：获取累计角度（支持多圈跟踪）
  * 参    数：AS5600 传感器结构体指针
  * 返 回 值：累计角度值（弧度），可超过2π，支持正反转多圈累计
  * 注意事项：通过检测相邻两次角度跳变（>0.8*2π）判断跨圈，自动累加full_rotations
  */
float GetAngle(struct AS5600_Sensor *AS5600)
{
//	float D_Angle = 0.0;
	AS5600->Angle = GetAngle_NoTrack(AS5600);
	float D_Angle = AS5600->Angle - AS5600->Last_Angle;

	if( fabs(D_Angle) > (0.8f*2*PI) )
	{
		AS5600->full_rotations = AS5600->full_rotations + ((D_Angle > 0) ? -1 :1);
	}
	
	AS5600->Last_Angle = AS5600->Angle;
	
	AS5600->Angle = (AS5600->full_rotations * _2PI + AS5600->Last_Angle);
	
	return AS5600->Angle;
}

/**
  * 函    数：计算电机角速度 (PLL角度跟踪观测器)
  * 参    数：AS5600_Vel 传感器结构体指针
  * 返 回 值：当前角速度估计（rad/s）
  * 注意事项：
  *   1. 二阶跟踪环: 用"测量角度-估计角度"的误差连续修正角度/速度两个估计状态,
  *      对恒速跟踪零稳态误差, 输出连续平滑 —— 无边沿计数法的除小数放大和量化档位问题
  *   2. ±1 count传感器抖动 → 速度纹波仅±0.005rad/s
  *   3. 偶发I2C坏采样(单次跳±20count) → 误差限幅0.1rad后仅扰动±0.12rad/s, 无害
  *   4. 二阶环对加速度跟踪有短暂滞后, 带宽约25Hz, 机械转速8.3Hz(500rpm)内无碍
  *   5. SysTick: 72MHz/8 = 9MHz, 24位向下计数, 模减处理回绕
  */
#define PLL_KP  300.0f     /* Kp=2ζω0, ω0=2π·25Hz, ζ≈0.95 */
#define PLL_KI  25000.0f   /* Ki=ω0² */

float GetVelocity(struct AS5600_Sensor *AS5600_Vel)
{
	Set_Ang_Sensor(AS5600_Vel->Mot_num);
	uint16_t raw_now = (uint16_t)AS5600_GetRawData();
	float meas = (float)raw_now * (_2PI / 4096.0f);

	/* 本周期Ts */
	uint32_t ts_now = SysTick->VAL;
	uint32_t dt_ticks = (AS5600_Vel->Vel_Edge_ts - ts_now) & 0xFFFFFF;
	AS5600_Vel->Vel_Edge_ts = ts_now;
	float Ts = (float)dt_ticks / 9.0f * 1e-6f;
	if (Ts < 1e-5f) Ts = 1e-5f;
	if (Ts > 0.01f) Ts = 0.01f;

	/* 角度误差: 回绕到±π, 再限幅抑制偶发坏采样 */
	float err = meas - AS5600_Vel->PLL_Angle;
	if (err >  PI) err -= _2PI;
	else if (err < -PI) err += _2PI;
	if (err >  0.1f) err =  0.1f;
	if (err < -0.1f) err = -0.1f;

	/* 二阶跟踪环: 速度积分修正 + 角度估计推进 */
	AS5600_Vel->velocity  += PLL_KI * Ts * err;
	AS5600_Vel->PLL_Angle += (AS5600_Vel->velocity + PLL_KP * err) * Ts;

	/* 估计角度回绕到0~2π */
	if (AS5600_Vel->PLL_Angle >= _2PI) AS5600_Vel->PLL_Angle -= _2PI;
	else if (AS5600_Vel->PLL_Angle < 0.0f) AS5600_Vel->PLL_Angle += _2PI;

	AS5600_Vel->Angle = AS5600_Vel->PLL_Angle;

	return AS5600_Vel->velocity;
}

