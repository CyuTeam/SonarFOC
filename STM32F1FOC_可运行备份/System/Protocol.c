#include "Protocol.h"
#include "Serial.h"
#include "DFOC.h"
#include "AS5600.h"
#include <stdio.h>

/* 调试绘图开关:
   1 = 100Hz发送CSV文本(VOFA+/串口绘图仪), 用于500rpm达速测试观测Uq是否顶限幅
   0 = 正常16字节二进制协议(接回船身主控时必须改回0) */
#define PLOT_DEBUG  1

/* 发送分频: TIM2更新中断 = 15kHz, 15000/SEND_DIVIDER = 实际发送频率 */
#define SEND_DIVIDER  30    /* 15000/30 = 500Hz */

/* 数据包结构体 (12字节, 自然对齐无填充) */
typedef struct {
	float M0_Iq;       /* 电机0 Iq电流(A), 正比于扭矩 */
	float M1_Iq;       /* 电机1 Iq电流(A), 正比于扭矩 */
	uint16_t M0_Count; /* 电机0编码器原始值 (0-4095) */
	uint16_t M1_Count; /* 电机1编码器原始值 (0-4095) */
} FOC_Data_t;

/**
 * @brief  将双电机Iq电流+编码器值打包为二进制帧, 通过USART1非阻塞发送给船体主控
 * @note   帧格式 (16字节):
 *         ┌──────┬──────┬──────────┬──────────┬───────────┬───────────┬──────────┬──────┐
 *         │ 0xAA │ 0x55 │ M0_Iq    │ M1_Iq    │ M0_Count  │ M1_Count  │ Checksum │ 0xBB │
 *         │ 帧头  │ 帧头  │ float(4B)│ float(4B)│ uint16(2B)│ uint16(2B)│ XOR(1B)  │ 帧尾  │
 *         └──────┴──────┴──────────┴──────────┴───────────┴───────────┴──────────┴──────┘
 *         小端序 | 总长16字节 | 校验范围: 字节2~13
 *
 *         调用频率: 由main循环中TIM2_Flag触发, 内部SEND_DIVIDER分频后 = 500Hz
 *         发送方式: 非阻塞(Serial_SendBuf → TXE中断逐字节发送), 不阻塞FOC控制环
 *         带宽占用: 16B × 500Hz × 10bit = 80000bps, 占115200波特率的69%
 */
void SendDataPacket(void)
{
#if PLOT_DEBUG
	/* 调试模式: 50Hz CSV文本, M1五列:
	   目标转速(rad/s), 实测转速(rad/s, T法), Uq(V), Iq(A), count(0~4095)
	   rpm = 前两列 × 9.549
	   判读: ①第1/2列对比看跟踪(低速稳定性) ②52.4rad/s档Uq是否顶到±12V(500rpm电压判决)
	         ③count为T法速度的对照基准(差分×60/4096/Δt得rpm) */
	extern float M1_Test_Target;   /* 定义在main.c */
	static uint16_t dbg_counter = 0;
	static char line[64];
	int len;

	if (++dbg_counter < 300) return;   /* 15000/300 = 50Hz */
	dbg_counter = 0;

	len = sprintf(line, "%.2f,%.2f,%.2f,%.2f,%u\n",
	              M1_Test_Target, Angle_Sensor1.velocity, M1_Uq, M1_Iq_raw, M1_count);
	Serial_SendBuf((uint8_t *)line, len);
#else
	static uint16_t counter = 0;
	static uint8_t frame[16];
	FOC_Data_t data;
	uint8_t checksum;
	uint8_t i;

	/* 分频: 每SEND_DIVIDER次调用才发送一次 */
	if (++counter < SEND_DIVIDER) return;
	counter = 0;

	/* 填充数据: Iq由DFOC电流环更新, 编码器值由AS5600 I2C读取更新 */
	data.M0_Iq    = M0_Iq_raw;
	data.M1_Iq    = M1_Iq_raw;
	data.M0_Count = M0_count;
	data.M1_Count = M1_count;

	/* 计算XOR校验和 (覆盖全部12字节数据) */
	checksum = 0;
	for (i = 0; i < sizeof(FOC_Data_t); i++)
	{
		checksum ^= ((uint8_t *)&data)[i];
	}

	/* 组装16字节帧: 帧头(2) + 数据(12) + 校验(1) + 帧尾(1) */
	frame[0] = 0xAA;
	frame[1] = 0x55;
	for (i = 0; i < sizeof(FOC_Data_t); i++)
	{
		frame[2 + i] = ((uint8_t *)&data)[i];
	}
	frame[14] = checksum;
	frame[15] = 0xBB;

	/* 非阻塞发送: 立即返回, TXE中断后台发送 */
	Serial_SendBuf(frame, 16);
#endif
}
