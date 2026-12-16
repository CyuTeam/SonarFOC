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
 *         spd(rpm), integ(A), iqcmd(A), target(rpm), fault(0/1),
 *         Ia, Ib, Ic(A, 相电流; Ia/Ib=零矢量中心实测, Ic=-(Ia+Ib)计算值;
 *         遥测25Hz对电频率欠采样→转动时呈带状点云非平滑正弦, 看包络不看形状;
 *         静息时应贴0, 偏离=零飘漂移)
 * @note   调用频率=控制环(~3.75kHz), 内部150分频 → 实际~25Hz(一行40ms,
 *         2026-12-15由300分频/12.5Hz上调——圆盘上位机逐样本印记的角分辨率
 *         翻倍; 2026-10-22原300分频由超时125行=10s实测标定, 勿按50Hz读时间轴;
 *         gt判据全链独立计时(gt_tick的dt), 不数CSV行, 上调无影响);
 *         判读: ①Id列应趋近0(Id闭环效果), Iq看电流波形与零飘
 *         ②spd列=速度环测速(差分+LPF), integ/iqcmd=速度环积分器与输出Iq命令
 *           (诊断: integ顶±1.2而电机不动→查电流/负载侧; integ小幅晃→反馈err被打回, 查spd列)
 *         ③target列=斜坡后实际目标——
 "命令没进环路"一眼可见(2026-10-22实发:
 *           V800被链路丢成~20rpm, 电机"爬行不加速"的元凶诊断列)
 *         发送方式: 非阻塞(Serial_SendBuf → TXE中断逐字节), 不阻塞FOC控制环
 */
extern float M1_Spd_Target;   /* 定义在main.c(模式3), 其余模式恒0 */

void SendDataPacket(void)
{
	static uint16_t dbg_counter = 0;
	static uint8_t mute = 0;  /* 1=调试口静默(部署形态; 台架看CSV改0); 声呐已走USART3分线, 此开关只管USART1 */
	if (mute) return;
	static char line[128];
	int len;

	if (++dbg_counter < 150) return;   /* 3750/150 ≈ 25Hz(12-15由300上调: 圆盘上位机逐样本印记的角分辨率翻倍; 一行~45B*25Hz≈11kbps<<115200) */
	dbg_counter = 0;

#if SONAR_DEBUG_SELF
	{   /* 自环测试簇: 每80ms从PB10发4字节, 跳线PB10↔PB11后应被自己收到(cnt=4 b0=A5) */
		static const uint8_t selftest[4] = {0xA5, 0x5A, 0x33, 0xCC};
		Sonar_SendReply(selftest, 4);
	}
#endif

#if SONAR_DEBUG_ECHO   /* 声呐链路诊断行: 每4行CSV替打一行(数值保留, 重接调试口也能看到最近一簇) */
	{
		static uint16_t diag_div = 0;
		static char diagline[56];
		if (++diag_div >= 4)
		{
			diag_div = 0;
			int l2 = sprintf(diagline, "#sonar bursts=%u cnt=%u b0=%02X fe=%u ore=%u\n",
			                  Dbg_Sonar_Bursts, Dbg_Sonar_LastCnt, Dbg_Sonar_LastB0,
			                  Dbg_Sonar_FE, Dbg_Sonar_ORE);
			Serial_SendBuf((uint8_t *)diagline, l2);
			return;
		}
	}
#endif

//	len = sprintf(line, "%.2f,%.2f,%.2f,%.2f,%u,%.1f,%.3f,%.3f,%.1f,%u,%.3f,%.3f,%.3f\n",
//	              M1_Uq, M1_Vd, M1_Iq_raw, M1_Id_raw, M1_count,
//	              M1_Spd_rpm, M1_SPD_PI.integ, M1_Spd_IqCmd, M1_Spd_Target,
//	              M1_DRV_Fault,
//	              Current_Sensor1.I_a, Current_Sensor1.I_b, Current_Sensor1.I_c);
//	Serial_SendBuf((uint8_t *)line, len);
	
	
	
	len = sprintf(line, "%.2f,%.2f,%u,%.1f,%.3f,%.3f,%.3f,%.3f\n",
	               M1_Uq,M1_Iq_raw, M1_count,
	              M1_Spd_rpm,M1_Spd_IqCmd,Current_Sensor1.I_a, Current_Sensor1.I_b, Current_Sensor1.I_c);
	Serial_SendBuf((uint8_t *)line, len);
}
