#include "stm32f10x.h"                  // Device header
#include "DFOC.h"
#include "TIM.h"
#include "Protocol.h"
#include "Serial.h"

#define    PI    3.14159265359f

int M0_PP = 11, M0_DIR = 1;
/* M1: 开环诊断实测值 —— 极对数=11(4096/370=11.07);
   DIR=-1: 电角度增加时转子机械反转(count减小), 相序与固件假设相反, 必须取反
   否则闭环转矩方向反向, 转子被锁死在校准点(通电不转的元凶) */
int M1_PP = 11, M1_DIR = -1;

float taretspeed0=0;
float taretspeed1=0;

float M1_Test_Target = 0;   /* 当前测试目标转速(rad/s, 斜坡后), 供CSV遥测 */

/* ================= 测试模式选择 =================
   0 = 正常串口控制模式(接船身主控)
   1 = 阶梯升速测试(自动5->500rpm, 测SPWM电压天花板)
   2 = 极对数诊断(开环慢扫电角度, 从count变化率反推真实极对数) */
#define TEST_MODE  1

#if TEST_MODE == 1
#define RPM_TO_RPS      0.10472f              /* rpm -> rad/s 换算 */
#define DWELL_CYCLES    (uint32_t)7000        /* 每级停留: ~1s @实际约7kHz(仅驱动M1时) */
#define HOLD_TOP_CYCLES (uint32_t)56000       /* 顶级500rpm停留: ~8s */
#define TARGET_SLEW     3.0e-4f               /* 目标斜坡: 每周期增量(rad/s), 约200rpm/s @7kHz */
static const uint16_t rpm_table[] = {5, 10, 50, 100, 200, 300, 400, 500};
#define RPM_STEPS  (sizeof(rpm_table) / sizeof(rpm_table[0]))
#endif

int main(void)
{
	Serial_Init(115200);
	Motor_en(); //电机使能
	FOC_Init(24.0);   /* 母线电压: 电池未充满时实际偏低, 占空比按24V算只会偏保守(输出偏低) */
	Systick_CountMode();  //初始化嘀嗒定时器
	FOC_TIM_Init();	//开启TIM2 15kHz标志位中断

#if TEST_MODE == 2
	/* ============ 极对数诊断模式 ============
	   开环固定Uq=3V, 电角度以1Hz匀速旋转(共20个电周期), 不经过任何PID/校准。
	   转子应像秒针一样缓慢匀速跟随旋转。
	   判读(看CSV第8列 M1_count):
	   - count匀速增长 → 电机在跟, 真实极对数 = 20 / (Δcount/4096)
	   - 转子眼睛可见在转但count不动 → 编码器磁铁与转子未耦合(装机问题)
	   - 转子完全不转 → 驱动/电机硬件问题
	   注: 此模式Uq列恒为0是正常的(没走PID), count列才是主角 */
	float elec = 0;
	while (1)
	{
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;

			static uint16_t div = 0;
			if (++div >= 15)                   /* 15000/15 = 1kHz步进 */
			{
				div = 0;
				elec += (2*PI) / 1000.0f;      /* 每ms走1/1000电圈 = 1电圈/秒 */
				if (elec > 20.0f * 2*PI)       /* 20秒(20个电周期)后停住 */
					elec = 20.0f * 2*PI;
			}

			GetAngle_NoTrack(&Angle_Sensor1);  /* 刷新M1_count遥测(不参与控制) */
			SetPhaseVoltage(&M1, 3.0f, elec);  /* 开环电压矢量, 转子应缓慢跟随 */
			SendDataPacket();
		}
	}

#elif TEST_MODE == 1
	/* ------- 阶梯升速测试(仅驱动M1): 目标带斜坡限速, 级间快速攀升 -------
	   只驱动M1: 省掉空置M0口的2次/周期I2C读取, 控制频率约翻倍到~7kHz
	   M0四列遥测将冻结, 忽略即可 */
	uint32_t cycle_cnt = 0;
	uint8_t step = 0;
	float target_now = 0;   /* 斜坡限速后的实际目标(rad/s), 从0平滑爬升 */

	while(1)
	{
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;

			/* 本级目标(全部跑完后目标为0) */
			float target_step = (step < RPM_STEPS) ? (rpm_table[step] * RPM_TO_RPS) : 0.0f;

			/* 目标斜坡: 限速逼近, 防阶跃电流冲击 (≈200rpm/s) */
			if (target_now < target_step)
				target_now = (target_now + TARGET_SLEW > target_step) ? target_step : target_now + TARGET_SLEW;
			else
				target_now = (target_now - TARGET_SLEW < target_step) ? target_step : target_now - TARGET_SLEW;

			M1_Test_Target = target_now;
			M1_Set_Velocity(target_now);

			if (step < RPM_STEPS)
			{
				/* 到达本级目标后才开始计停留: 斜坡时间不再挤占停留时间,
				   否则斜坡超过停留时长的级会被跳级, 阶梯塌陷成连续爬升 */
				if (target_now == target_step)
				{
					cycle_cnt++;
					if (cycle_cnt >= ((step == RPM_STEPS - 1) ? HOLD_TOP_CYCLES : DWELL_CYCLES))
					{
						cycle_cnt = 0;
						step++;
					}
				}
			}

			SendDataPacket();
		}
	}
#else
	/* ------- 正常模式: 串口控制 + 丢控超时保护 ------- */
	while(1)
	{
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;

			/* 丢控保护: 递增超时计数器(饱和), 串口ISR归零 */
			if (Serial_Timeout_Cnt <= SERIAL_TIMEOUT_TICKS)
				Serial_Timeout_Cnt++;

			if (Serial_Timeout_Cnt > SERIAL_TIMEOUT_TICKS)
			{
				/* 超时: 直接切零电流, 电机自由停转 */
				M0_Set_CurTorque(0);
				M1_Set_CurTorque(0);
			}
			else
			{
				/*****当foc主控负责速度、位置环控制时*****/
//				M0_Set_Velocity_Angle(M0_Target);
//				M1_Set_Velocity_Angle(M1_Target);
				/******************************************/

				/*****当船身主控负责速度、位置环控制时*****/
//				M0_Set_CurTorque(M0_Target);
//				M1_Set_CurTorque(M0_Target);
				/******************************************/

				/*****当船身主控负责位置环控制时*****/
				M0_Set_Velocity(M0_Target);
				M1_Set_Velocity(M1_Target);
				/******************************************/
			}

			SendDataPacket();
		}
	}
#endif
}
