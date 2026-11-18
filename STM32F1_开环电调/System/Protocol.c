/**
 * @file    Protocol.c
 * @brief   CSV遥测: 50Hz发送一行(VOFA+/串口绘图仪), 非阻塞不阻塞控制环
 */

#include "Protocol.h"
#include "Serial.h"
#include "DFOC.h"
#include "AS5600.h"
#include <stdio.h>

/**
 * @brief  发送M1遥测CSV行: Uq(V), Vd(V), Iq_raw(A), Id_raw(A), count(0~4095),
 *         spd(rpm), integ(A), iqcmd(A), target(rpm), fault(0/1)
 * @note   调用频率=控制环(~3.75kHz), 内部300分频 → 实际~12.5Hz(一行80ms,
 *         2026-10-22由超时125行=10s实测标定, 勿按50Hz读时间轴);
 *         判读: ①Id列应趋近0(Id闭环效果), Iq看电流波形与零飘
 *         ②spd列=速度环测速(差分+LPF), integ/iqcmd=速度环积分器与输出Iq命令
 *           (诊断: integ顶±1.2而电机不动→查电流/负载侧; integ小幅晃→反馈err被打回, 查spd列)
 *         ③target列=斜坡后实际目标——"命令没进环路"一眼可见(2026-10-22实发:
 *           V800被链路丢成~20rpm, 电机"爬行不加速"的元凶诊断列)
 *         发送方式: 非阻塞(Serial_SendBuf → TXE中断逐字节), 不阻塞FOC控制环
 */
extern float M1_Spd_Target;   /* 定义在main.c; 开环电调=油门命令(-1~+1) */
extern float OL_ImagRms;      /* 定义在OpenLoop_ESC.c: 相电流幅值RMS(功率对账列) */
/* 开环电调列含义(OpenLoop_ESC.c填充): Uq=输出电压('B'命令可运行时覆盖),
   Vd=相电流幅值|I|瞬时值, 第7列=幅值RMS(250ms, 功率对账P_cu≈1.5×RMS²×R相),
   Iq/Id=按开环角度解算, count=0(未装编码器恒0), spd=电频率换算rpm
   (给定值!非实测), iqcmd=0, target=油门, fault=DRV故障 */

void SendDataPacket(void)
{
	static uint16_t dbg_counter = 0;
	static uint8_t mute = 0;  /* 开环电调: 默认开CSV遥测(列含义见下注) */
	if (mute) return;
	static char line[96];
	int len;

	if (Sonar_Link_Alive) return;   /* 声呐链路占用串口: CSV遥测静音 */
	if (++dbg_counter < 300) return;   /* 3750/300 ≈ 12.5Hz */
	dbg_counter = 0;

//	len = sprintf(line, "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u\n",
//	              M1_Uq, M1_Vd, M1_Iq_raw, M1_Id_raw,
//	              Current_Sensor1.I_a, Current_Sensor1.I_b, M1_count);
	len = sprintf(line, "%.2f,%.2f,%.2f,%.2f,%u,%.1f,%.2f,%.3f,%.1f,%u\n",
	              M1_Uq, M1_Vd, M1_Iq_raw, M1_Id_raw, M1_count,
	              M1_Spd_rpm, OL_ImagRms, M1_Spd_IqCmd, M1_Spd_Target,
	              M1_DRV_Fault);
	Serial_SendBuf((uint8_t *)line, len);
}
