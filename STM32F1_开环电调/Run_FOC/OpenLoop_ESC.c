/**
 * @file    OpenLoop_ESC.c
 * @brief   开环V/F电调控制实现 —— 仿FOC工程的开环电调(替换CangyuShip两路外购电调)
 *          复用: SetPhaseVoltage(SVPWM调制+Vbus限幅+DRV互锁, DFOC.c勿改),
 *                PWM_Init/电流采样(仅遥测), 串口CSV遥测
 *          架构(2026-11-14精简): 例程式恒压/压频开环驱动 + PA0油门捕获,
 *                只保留三条电调端底线保护: PWM线失控100ms归零 / DRV nFAULT互锁 /
 *                电压天花板(U_MAX与Vbus/√3); 限流环/编码器失步/过流互锁已删除
 *                (限流环会在拉入同步瞬态砍电压=转矩塌陷自持振荡, 永不同步的元凶;
 *                 编码器未装; 详见git级历史注释, 若需恢复参考旧版文件头说明)
 *
 *          控制律: 目标电频率f_tgt=油门×F_MAX → 斜坡逼近f(限DF_MAX)
 *          → 电压U=U_MIN+KVF·|f| → 角度θ+=2π·f·Ts → SetPhaseVoltage(0,U,θ)
 *          起动: 先ALIGN固定矢量拖转子对齐(T_ALIGN), 再从F_START低频起步爬升
 */

#include "stm32f10x.h"
#include "DFOC.h"
#include "Serial.h"
#include "pwm_in.h"
#include "OpenLoop_ESC.h"
#include <math.h>

/* ================= 开环V/F参数区(换电机/推进器只改这里) ================= */
#define OL_VBUS          24.0f   /* 母线电压V: SetPhaseVoltage限幅基准(Vbus/√3);
                                   2026-11-14台架电源24V(原16.7=4S设定, 实际24V下
                                   输出电压虚高44%); 上船按电池实际电压改回 */
#define OL_PP            7       /* 极对数: 仅遥测换算rpm, 不参与控制 */
#define OL_F_MAX_ELEC    30.0f   /* 满油门电频率Hz. 2026-11-14: 恒压3V已验证9.9Hz
                                   同步(例程同点可跑通), 上限暂放30Hz≈257rpm,
                                   待'B'电压覆盖逐档扫出同步边界后按实测定稿 */
#define OL_F_START_ELEC  0.5f    /* 起动电频率Hz(过低抖动, 过高失步) */
#define OL_DF_MAX        20.0f   /* 电频率爬升率Hz/s(升/降频同限; 升频快易失步) */
#define OL_U_ALIGN       3.0f    /* 转子对齐电压V(原工程Check_Sensor用5V可拖动) */
#define OL_T_ALIGN_MS    500     /* 对齐保持ms(转子+螺旋桨惯量越大越长) */
#define OL_U_MIN         3.0f    /* 电压曲线起始V. 当前=恒压U(f)=3.0V(KVF=0):
                                   例程复刻(例程恒Uq经钳位削顶后有效~2V量级),
                                   同步边界扫出后恢复为 V(F_MAX)=U_MAX 的斜线 */
#define OL_U_MAX         3.0f    /* 电压天花板V(24V母线线性区13.86V内) */
#define OL_DEADBAND_US   30      /* 停止死区: 脉宽在1500±30us内视为停 */
#define OL_THR_START     0.10f   /* 起动油门门限≈脉宽偏离中位80us(与死区构成回差) */
#define OL_LOST_TICKS    1500    /* PWM失控: 100ms无有效帧→油门归零(15kHz计) */
#define OL_STOP_HZ       0.2f    /* RUN态降频到此值以下且油门为零→回IDLE */
#define OL_THR_LIMIT     1.00f   /* 调试油门限幅(串口/PWM两路命令都封顶);
                                   参数定稿后建议改回0.5~1.0按船况 */
/* 台架模式: PWM无输入时允许串口'V±油门\n'(V0.5=50%前进), 命令保持至下一条(发一次即持续, V0停) */
#define OL_BENCH_SERIAL  1

/* 派生常量 */
#define OL_TS            (1.0f / 15000.0f)                  /* 控制周期s(15kHz) */
#define OL_KVF           ((OL_U_MAX - OL_U_MIN) / OL_F_MAX_ELEC)  /* V/F斜率V/Hz */
#define _2PI             6.28318530718f

/* DRV故障轮询(DFOC.c定义, 未列于DFOC.h, 原样引用勿改DFOC.c) */
extern void DRV_Fault_Poll(void);
extern float voltage_power_supply;
extern float M1_Spd_Target;   /* 定义在main.c(Protocol.c遥测列引用) */
extern float M1_Uq_Cmd;       /* 定义在Serial.c('B'命令), 开环用作台架电压覆盖V */

/* 遥测量 */
float   OL_Throttle = 0.0f;
float   OL_FreqElec = 0.0f;
float   OL_ImagRms = 0.0f;    /* 相电流幅值RMS(250ms时间常数): 功率对账用 */
uint8_t OL_State = OL_STATE_IDLE;

/* 零矢量输出: 三相CCR=0(下管全开), 不开关无损耗; 顺带保持DRV故障轮询节拍 */
static void OL_ZeroVolts(void)
{
	DRV_Fault_Poll();
	M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);
}

/* 脉宽→双向油门: 死区内0, 死区外线性映射±(500-死区)us→±1 */
static float ThrottleFromPulse(uint16_t pulse)
{
	int d = (int)pulse - 1500;              /* -500~+500 */
	if (d > OL_DEADBAND_US)       d -= OL_DEADBAND_US;
	else if (d < -OL_DEADBAND_US) d += OL_DEADBAND_US;
	else return 0.0f;
	return constrain((float)d / (500.0f - OL_DEADBAND_US), -1.0f, 1.0f);
}

/* 系统初始化(替代FOC_Init): 开环无编码器/无环路增益, 只备PWM/电流采样/油门捕获 */
void OpenLoop_Init(void)
{
	voltage_power_supply = OL_VBUS;
	PWM_Init();                          /* 三相15kHz中心对齐 + TIM2 TRGO(ADC触发) */
	DRV_Fault_Init();                    /* PC14 nFAULT输入 */
	AD_Init();                           /* ADC1注入组: PB0(Ia)/PB1(Ib) */
	CurrSense_Init(&Current_Sensor1);    /* 零飘校准(上电电机静止, 电流仅遥测) */
	PWMIN_Init();                        /* PA0油门捕获(TIM4时基+EXTI0双沿) */
}

/* 执行一步(15kHz): 油门源仲裁 → 电流采样(遥测) → 状态机 → 遥测 */
void OpenLoop_Tick(void)
{
	static uint8_t  state = OL_STATE_IDLE;
	static uint32_t align_cnt = 0;
	static uint16_t lost_cnt = 0;         /* 距最近有效PWM帧的tick数 */
	static float    f_elec = 0.0f;        /* 当前电频率Hz(带符号) */
	static float    angle = 0.0f;         /* 开环电角度rad */
	float thr = 0.0f;
	float u_out = 0.0f;
	float i_mag = 0.0f;                   /* 相电流Clarke幅值(遥测) */

	/* ---- 1. 油门源仲裁: PWM输入优先; PWM失控后台架串口兜底; 全断→0 ---- */
	if (PWMIN_NewFrame)
	{
		PWMIN_NewFrame = 0;
		lost_cnt = 0;
		thr = ThrottleFromPulse(PWMIN_PulseUs);
	}
	else
	{
		if (lost_cnt < OL_LOST_TICKS) lost_cnt++;
#if OL_BENCH_SERIAL
		if (lost_cnt >= OL_LOST_TICKS)  /* PWM断链: 台架串口油门, 保持最后一条'V'命令 */
		{
			thr = constrain(M1_Spd_Cmd, -1.0f, 1.0f);   /* 'V0.5\n'发一次=持续50%前进, V0停 */
		}
#endif
	}
	/* 调试限幅: 无论命令源给多少, 油门绝对值封顶OL_THR_LIMIT */
	thr = constrain(thr, -OL_THR_LIMIT, OL_THR_LIMIT);
	OL_Throttle = thr;

	/* ---- 2. 相电流采样(仅遥测: Vd列=瞬时幅值, 第7列=250ms RMS) ---- */
	GetPhaseCurrent(&Current_Sensor1);
	{
		/* Clarke两传感器式(与cal_IdIq同): Iβ=(Ia+2Ib)/√3, 幅值=相电流幅值 */
		float ia  = Current_Sensor1.I_a;
		float ibe = 0.57735026919f * ia + 1.15470053838f * Current_Sensor1.I_b;
		i_mag = sqrtf(ia * ia + ibe * ibe);
	}
	{
		static float ii_avg = 0.0f;
		ii_avg += (i_mag * i_mag - ii_avg) * (OL_TS / 0.25f);
		OL_ImagRms = sqrtf(ii_avg);
	}

	/* ---- 3. 状态机 ---- */
	switch (state)
	{
	case OL_STATE_IDLE:
		OL_ZeroVolts();
		f_elec = 0.0f;
		angle = 0.0f;
		if (fabsf(thr) >= OL_THR_START)    /* 越过起动门限才对齐(与死区构成回差) */
		{
			state = OL_STATE_ALIGN;
			align_cnt = 0;
		}
		break;

	case OL_STATE_ALIGN:
		align_cnt++;
		SetPhaseVoltage(0.0f, OL_U_ALIGN, 0.0f);   /* 固定矢量θ=0拖转子对齐 */
		u_out = OL_U_ALIGN;
		if (thr == 0.0f)                   /* 对齐中松油门: 直接回停止 */
		{
			state = OL_STATE_IDLE;
			break;
		}
		if (align_cnt >= (uint32_t)OL_T_ALIGN_MS * 15u)
		{
			state = OL_STATE_RUN;
			f_elec = (thr >= 0.0f ? 1.0f : -1.0f) * OL_F_START_ELEC;
		}
		break;

	case OL_STATE_RUN:
	{
		/* 目标电频率=油门×上限, 斜坡逼近(失控时thr=0自然降频停转) */
		float f_tgt = thr * OL_F_MAX_ELEC;
		f_elec += constrain(f_tgt - f_elec, -OL_DF_MAX * OL_TS, OL_DF_MAX * OL_TS);

		/* 角度积分(每拍归一化, 防float大数精度流失) */
		angle += _2PI * f_elec * OL_TS;
		if (angle >= _2PI)      angle -= _2PI;
		else if (angle < 0.0f)  angle += _2PI;

		/* 电压曲线(SetPhaseVoltage内另有Vbus/√3硬限幅兜底) */
		u_out = OL_U_MIN + OL_KVF * fabsf(f_elec);
		if (u_out > OL_U_MAX) u_out = OL_U_MAX;

		/* 台架电压覆盖(2026-11-14): 串口'B'+电压V直接指定恒压(B0=回编译值),
		   0.2~12V内有效(12V=24V母线线性区内硬顶);
		   用法: 先B设电压再升油门档, 逐档找出各频率的同步边界→实测V/F曲线;
		   注意无限流环, 失步时电流≈U/R相, 每档≤10s并盯母线电流 */
		if (M1_Uq_Cmd >= 0.2f && M1_Uq_Cmd <= 12.0f) u_out = M1_Uq_Cmd;

		SetPhaseVoltage(0.0f, u_out, angle);

		/* 油门回零且已降频到近停 → 回IDLE(零矢量静止, 免持续磁场发热) */
		if (thr == 0.0f && fabsf(f_elec) < OL_STOP_HZ)
			state = OL_STATE_IDLE;
		break;
	}

	case OL_STATE_FAULT:                   /* 防御分支: 当前无故障源, 不可达 */
	default:
		OL_ZeroVolts();
		f_elec = 0.0f;
		angle = 0.0f;
		if (thr == 0.0f) state = OL_STATE_IDLE;
		break;
	}

	OL_FreqElec = f_elec;
	OL_State = state;

	/* ---- 4. 遥测(复用SendDataPacket列, 列含义见Protocol.c注) ---- */
	cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, angle, &M1_Id_raw, &M1_Iq_raw);
	M1_Uq = u_out;
	M1_Vd = i_mag;
	M1_Spd_rpm = f_elec * 60.0f / (float)OL_PP;   /* 遥测: 电频率→机械rpm(给定值非实测) */
	M1_Spd_IqCmd = 0.0f;
	M1_Spd_Target = thr;                          /* 遥测: 目标列=油门命令 */
}
