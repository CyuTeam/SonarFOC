/**
 * @file    Protocol.c
 * @brief   CSV遥测(2026-11-20极简化): 调试口输出开环V/F运行状态, 非阻塞
 */

#include "Protocol.h"
#include "Serial.h"
#include "OpenLoop_ESC.h"
#include <stdio.h>

/**
 * @brief  发送CSV遥测行: throttle(-1~+1), f_elec(Hz带符号), U_out(V),
 *         rpm(电频率换算给定值非实测), state(0=IDLE 1=ALIGN 2=RUN)
 * @note   调用频率=控制环15kHz, 内部300分频 → 实际50Hz一行;
 *         发送方式: 非阻塞(Serial_SendBuf → TXE中断逐字节), 不阻塞控制环
 */
void SendDataPacket(void)
{
	static uint16_t dbg_counter = 0;
	static char line[96];
	int len;

	if (++dbg_counter < 300) return;
	dbg_counter = 0;

	len = sprintf(line, "%.3f,%.2f,%.2f,%.1f,%u\n",
	              OL_Throttle, OL_FreqElec, OL_Uout, OL_Rpm, OL_State);
	Serial_SendBuf((uint8_t *)line, len);
}
