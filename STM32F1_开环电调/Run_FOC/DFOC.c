/**
 * @file    DFOC.c
 * @brief   M1双电流环FOC: 逆Park+扇区法SVPWM调制, 编码器电角度,
 *          Id→0/Iq命令双电流环, 速度环级联; 电机参数集中在main.c
 */

#include "stm32f10x.h"
#include "DFOC.h"
#include "Serial.h"
#include <stdio.h>

/* 数学常量 */
#define PI         3.14159265359f
#define _3PI_2     4.71238898f       /* 3*PI/2 */
#define _1_SQRT3   0.57735026919f    /* 1/sqrt(3) */
#define _2_SQRT3   1.15470053838f    /* 2/sqrt(3) */
#define SQRT3      1.73205080757f    /* sqrt(3) */

/* M1实例 */
struct Motor_ M1 = {0};
struct AS5600_Sensor Angle_Sensor1 = {1};
struct Current_Sensor Current_Sensor1 = {1};

float voltage_power_supply = 0;         /* 母线电压(FOC_Init设定) */
float UQ_LIMIT_BENCH = 8.0f;            /* 台架Uq限幅V(瓶颈=电流采样量程±1.65A, 低速工况够用) */
float M1_zero_elc_Angle = 0;            /* M1零电角度(上电校准值) */
float M1_Iq_raw = 0;                    /* M1原始Iq电流(遥测) */
float M1_Id_raw = 0;                    /* M1原始Id电流(遥测) */
float M1_Uq = 0;                        /* M1当前输出Uq(V, 遥测) */
float M1_Vd = 0;                        /* M1当前输出Vd(V, Id闭环输出, 遥测) */

/* 双电流环PI: Iq环(命令电流)→Uq, Id环(目标0)→Vd压交叉耦合力矩角
   被控对象dq轴均为 R+sL 一阶系统; 教科书式零极点对消整定: Kp=L·ωc, Ki=R·ωc
   → 闭环≈带宽ωc的一阶环节。增益不在此硬编码,
   CurrentLoop_Init()按main.c参数区的R/L/ωc自动计算(换电机只改main.c) */
struct PI_S M1_ID_PI = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0};
struct PI_S M1_IQ_PI = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0};

/* 台架Iq命令限幅(A): 电流采样量程±1.65A(2A/V×3.3V), 留裕量 */
float IQ_LIMIT_BENCH = 1.2f;

/* 速度环PI: 级联在Iq环外, 输出=Iq命令(A), 增益main.c现场整定 */
struct PI_S M1_SPD_PI = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0};
float M1_Spd_rpm = 0;                   /* M1机械转速rpm(LPF后, 遥测) */
float M1_Spd_IqCmd = 0;                 /* 速度环输出Iq命令(A, 遥测; 方向已含M1_DIR折算) */

extern float M1_SPD_KP, M1_SPD_KI, M1_SPD_TF;   /* 速度环参数, 定义在main.c */
extern float M1_SPD_FF;                         /* 静摩擦前馈电流A, 定义在main.c */

extern int M1_PP , M1_DIR ;             /* M1极对数/方向, 定义在main.c */

/* PI控制器: SysTick实测Ts(9MHz), 积分/输出双重限幅(抗饱和) */
static float PI_Update(struct PI_S *p, float err)
{
	uint32_t ts_now = SysTick->VAL;
	float Ts = 1.0f/15000.0f;                        /* 默认标称控制周期 */
	if (p->primed)
	{
		float dt = (float)((p->ts_last - ts_now) & 0xFFFFFF) / 9.0f * 1e-6f;
		if (dt > 1e-5f && dt < 0.01f) Ts = dt;       /* 合法范围才采用实测值 */
	}
	p->primed = 1;
	p->ts_last = ts_now;

	p->integ += p->Ki * Ts * err;
	p->integ = constrain(p->integ, -p->out_max, p->out_max);

	float out = p->Kp * err + p->integ;
	return constrain(out, -p->out_max, p->out_max);
}

/* Id闭环执行一步: 目标Id=0, 输入M1_Id_raw(cal_IdIq已填充), 返回Vd */
float M1_IdLoop(void)
{
	return PI_Update(&M1_ID_PI, 0.0f - M1_Id_raw);
}

/* Iq电流闭环执行一步: 输入目标Iq(A), 输入M1_Iq_raw(cal_IdIq已填充), 返回Uq */
float M1_IqLoop(float iq_ref)
{
	return PI_Update(&M1_IQ_PI, iq_ref - M1_Iq_raw);
}

/* 双电流环增益: Kp=L·ωc, Ki=R·ωc(零极点对消), 输出限幅=台架电压天花板 */
void CurrentLoop_Init(void)
{
	float Kp = M1_LS * M1_CUR_BW;
	float Ki = M1_RS * M1_CUR_BW;

	M1_ID_PI.Kp = Kp;  M1_ID_PI.Ki = Ki;  M1_ID_PI.out_max = UQ_LIMIT_BENCH;
	M1_IQ_PI.Kp = Kp;  M1_IQ_PI.Ki = Ki;  M1_IQ_PI.out_max = UQ_LIMIT_BENCH;
}

/* 速度环分频: 3分频执行(≈1.03kHz@3.1kHz控制环), PI节拍≈0.97ms */
#define SPD_DIV  3

/* 测速滑窗长度(速度环节拍数): 差分窗=(N-1)×节拍; 9→7.8ms→量化1.9rpm/LSB(15rpm≈8LSB);
   加长降量化但增滞后; 需求放宽到15rpm后允许缩窗, Kp天花板随之抬升 */
#define SPD_WIN_TICKS  9

/* 速度环执行一步: 目标rpm→Iq命令; 测速=count滑窗差分+LPF, 输出×M1_DIR折算方向 */
float M1_SpdLoop(float spd_ref_rpm)
{
	static uint8_t  div_cnt = 0;
	static uint16_t cnt_hist[SPD_WIN_TICKS];
	static uint32_t ts_hist[SPD_WIN_TICKS];
	static uint8_t  hist_idx = 0, hist_fill = 0;
	static uint32_t ts_tick_last = 0;

	if (++div_cnt < SPD_DIV) return M1_Spd_IqCmd;
	div_cnt = 0;

	/* ---- 测速: 机械角度滑窗差分(回绕折算到±半圈); PI按节拍更新 ---- */
	uint32_t ts_now = SysTick->VAL;
	if (hist_fill >= SPD_WIN_TICKS)
	{
		uint8_t old = (hist_idx + 1) % SPD_WIN_TICKS;   /* 最老样本 */
		float dt_win  = (float)((ts_hist[old] - ts_now) & 0xFFFFFF) / 9.0f * 1e-6f;
		float dt_tick = (float)((ts_tick_last - ts_now) & 0xFFFFFF) / 9.0f * 1e-6f;
		if (dt_win > 1e-4f && dt_win < 0.1f && dt_tick > 1e-5f && dt_tick < 0.05f)
		{
			int d = (int)M1_count - (int)cnt_hist[old];
			if (d > 2048)       d -= 4096;    /* 0/4095回绕折算 */
			else if (d < -2048) d += 4096;
			float rpm = (float)d * (60.0f / 4096.0f) / dt_win;   /* count差 → rpm */

			/* 瞬态限幅: 削孤立测速尖峰防积分器被暗杀(按窗口时长放宽) */
			float rpm_step_max = 30000.0f * dt_win;
			rpm = constrain(rpm, M1_Spd_rpm - rpm_step_max, M1_Spd_rpm + rpm_step_max);

			/* 一阶LPF: α按更新节拍取(时间基准=节拍而非窗长, 否则Tf被隐性缩短) */
			M1_Spd_rpm += (rpm - M1_Spd_rpm) * (dt_tick / (M1_SPD_TF + dt_tick));

			/* 速度PI + 静摩擦前馈(目标非零按方向垫Iq, 免积分慢攒引发stick-slip) */
			float ff = (spd_ref_rpm > 0.0f) ? M1_SPD_FF
			        : (spd_ref_rpm < 0.0f) ? -M1_SPD_FF : 0.0f;
			float iq_raw = (float)M1_DIR
			             * constrain(PI_Update(&M1_SPD_PI, spd_ref_rpm - M1_Spd_rpm) + ff,
			                         -IQ_LIMIT_BENCH, IQ_LIMIT_BENCH);

			/* Iq命令斜坡护杙5A/s(只防大冲击, 不干扰环路动态) */
			float iq_step = 5.0f * dt_tick;
			M1_Spd_IqCmd += constrain(iq_raw - M1_Spd_IqCmd, -iq_step, iq_step);
		}
	}
	if (hist_fill < SPD_WIN_TICKS) hist_fill++;
	cnt_hist[hist_idx] = M1_count;
	ts_hist[hist_idx] = ts_now;
	hist_idx = (hist_idx + 1) % SPD_WIN_TICKS;
	ts_tick_last = ts_now;
	return M1_Spd_IqCmd;
}

/* 速度环增益设定(现场整定) */
void SpeedLoop_Init(void)
{
	M1_SPD_PI.Kp = M1_SPD_KP;
	M1_SPD_PI.Ki = M1_SPD_KI;
	M1_SPD_PI.out_max = IQ_LIMIT_BENCH;   /* 输出=Iq命令, 压在台架电流限幅内 */
}

/* 电机使能: PA2输出使能DRV驱动(高有效, 改版由PA8移至PA2) */
void Motor_en(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);

	GPIO_SetBits(GPIOA, GPIO_Pin_2);
}

/* ---- DRV故障输入: nFAULT(PC14, 改版新增, 低有效) ---- */
#define DRV_FAULT_ACTIVE_LOW  1     /* 1=nFAULT低有效(栅驱惯例, DRV830x等); 高有效改0 */
#define FAULT_DB_TICKS        31    /* 翻转去抖: 31周期×~3.1kHz≈10ms, 滤振铃与上电暂态 */

uint8_t M1_DRV_Fault = 0;           /* 1=DRV故障互锁中(遥测; 期间三相占空比恒0=零矢量) */

/* DRV故障脚初始化: PC14上拉输入(板上无LSE, OSC32IN复用为GPIO) */
void DRV_Fault_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC,ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;   /* 内部上拉: nFAULT常开漏, 无外部上拉也可读 */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14;
	GPIO_Init(GPIOC,&GPIO_InitStructure);
}

/* DRV故障轮询(SetPhaseVoltage每周期调用): 状态翻转需连续FAULT_DB_TICKS周期确认,
   边沿一次性上报(非阻塞, 声呐链路占用串口时只互锁不发文, 免污染协议帧) */
void DRV_Fault_Poll(void)
{
	static uint8_t db_cnt = 0;
	uint8_t level  = (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_14) == Bit_SET) ? 1 : 0;
	uint8_t faulty = DRV_FAULT_ACTIVE_LOW ? (uint8_t)!level : level;

	if (M1_DRV_Fault != faulty)
	{
		if (++db_cnt >= FAULT_DB_TICKS)
		{
			db_cnt = 0;
			M1_DRV_Fault = faulty;
			if (!Sonar_Link_Alive)
			{
				if (faulty) Serial_SendBuf((uint8_t *)"DRV FAULT\n", sizeof("DRV FAULT\n") - 1);
				else        Serial_SendBuf((uint8_t *)"DRV OK\n",    sizeof("DRV OK\n") - 1);
			}
		}
	}
	else db_cnt = 0;
}

//限制幅值
float constrain(float amt, float low, float high)
{
	 return ((amt<low)?(low):((amt)>(high)?(high):(amt)));
}

//将角度归化到0-2PI
float normalizeAngle(float angle)
{
	float a = fmodf(angle, 2*PI);
	return ((a>=0) ? a : (a + 2*PI));
}

/* SVPWM线性区电压上限 = Vbus/√3 (24V母线 ≈ 13.86V, SPWM只有Vbus/2=12V) */
float UQ_Limit(void)
{
	return voltage_power_supply / SQRT3;
}

/* 获取M1电角度 = 机械角度 × 极对数 × 方向 − 零位偏移 */
float M1_electricAngle(void)
{
	return normalizeAngle((GetAngle_NoTrack(&Angle_Sensor1) * M1_PP * M1_DIR) - M1_zero_elc_Angle);
}

/* FOC调制核心: 逆Park(Ud,Uq) + 扇区法SVPWM
   对逆Park输出的空间矢量做6基本矢量解算: X/Y/Z判扇区 → 相邻矢量作用时间t1/t2
   → 零矢量对半分 → 合成三相Tcm占空比; 七段式开关序列由中心对齐计数器硬件自动生成;
   Ud=0时逆Park退化为旧版约定, M1_DIR与零位校准语义不变 */
void SetPhaseVoltage(float Ud, float Uq, float angle_el)
{
	/* DRV故障互锁: nFAULT有效期间三相占空比恒0(零矢量000, 下管全开),
	   在唯一输出路径拦截 → 四个测试模式与零位校准全覆盖; 故障解除自动恢复闭环 */
	DRV_Fault_Poll();
	if (M1_DRV_Fault)
	{
		M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);
		return;
	}

	/* 电压矢量幅值限幅: |U|=√(Ud²+Uq²) ≤ Vbus/√3 (六边形内切圆=SVPWM线性区),
	   超限等比缩放两轴保持方向; 同时保证后续 t1+t2 ≤ 1 */
	float mag = sqrtf(Ud*Ud + Uq*Uq);
	float lim = UQ_Limit();
	if (mag > lim && mag > 0.0f)
	{
		float scale = lim / mag;
		Ud *= scale;
		Uq *= scale;
	}

	/* 逆Park变换: Ud,Uq(转子dq坐标系) -> Ualpha,Ubeta(定子αβ坐标系) */
	M1.Ualpha = Ud*cosf(angle_el) - Uq*sinf(angle_el);
	M1.Ubeta  = Ud*sinf(angle_el) + Uq*cosf(angle_el);

	/* 逆Clarke: 仅作调试观测(M1结构体), 不参与调制(投影内容已折入t1/t2) */
	M1.Ua =  M1.Ualpha;
	M1.Ub = (-M1.Ualpha + SQRT3*M1.Ubeta) / 2;
	M1.Uc = (-M1.Ualpha - SQRT3*M1.Ubeta) / 2;

	/* ① X/Y/Z辅助量 = 矢量对三个相位轴的投影 */
	float X = M1.Ubeta;
	float Y = (SQRT3*M1.Ualpha - M1.Ubeta) / 2.0f;
	float Z = (-SQRT3*M1.Ualpha - M1.Ubeta) / 2.0f;

	/* ② 判扇区: 矢量角所在60°区间(1~6)
	   X/Y/Z符号 ⇔ 相电压排序(X>0↔Ub>Uc, Y>0↔Ua>Ub, Z>0↔Uc>Ua),
	   每个分支的两个条件链出唯一排序, 条件互斥(任两符号强制第三个, X+Y+Z≡0) */
	uint8_t sector;
	if      (X > 0 && Y > 0) sector = 1;   /* Ua>Ub>Uc */
	else if (Y < 0 && Z < 0) sector = 2;   /* Ub>Ua>Uc */
	else if (X > 0 && Z > 0) sector = 3;   /* Ub>Uc>Ua */
	else if (X < 0 && Y < 0) sector = 4;   /* Uc>Ub>Ua */
	else if (Y > 0 && Z > 0) sector = 5;   /* Uc>Ua>Ub */
	else                     sector = 6;   /* 仅剩Ua>Uc>Ub */

	/* ③ 相邻两基本矢量作用时间占比: t = √3·|U|·sin(夹角)/Vbus, 用X/Y/Z投影表示 */
	float k = SQRT3 / voltage_power_supply;
	float t1, t2;
	switch (sector)
	{
	case 1:  t1 =  k*Y; t2 =  k*X; break;
	case 2:  t1 = -k*Z; t2 = -k*Y; break;
	case 3:  t1 =  k*X; t2 =  k*Z; break;
	case 4:  t1 = -k*Y; t2 = -k*X; break;
	case 5:  t1 =  k*Z; t2 =  k*Y; break;
	default: t1 = -k*X; t2 = -k*Z; break;   /* 扇区6(与扇区3互为取反) */
	}

	/* ④ 零矢量时间: 剩余占比对半分给V0(000)/V7(111), 由硬件分置于计数器峰/谷 */
	float t0 = 0.5f*(1.0f - t1 - t2);
	if (t0 < 0.0f) t0 = 0.0f;    /* 数值护栏(①限幅已保证理论非负) */

	//写出七段式和空间矢量对应的时间，然后a,b,c相的时间是有上桥臂导通的空间矢量对应的时间加t0（天然导通）
	float da, db, dc;
	switch (sector)
	{
	case 1:  da = t0+t1+t2; db = t0+t2;    dc = t0;        break;
	case 2:  da = t0+t1;    db = t0+t1+t2; dc = t0;        break;
	case 3:  da = t0;       db = t0+t1+t2; dc = t0+t2;     break;
	case 4:  da = t0;       db = t0+t1;    dc = t0+t1+t2;  break;
	case 5:  da = t0+t2;    db = t0;       dc = t0+t1+t2;  break;
	default: da = t0+t1+t2; db = t0;       dc = t0+t1;     break;   /* 扇区6 */
	}

	M1.dc_a = constrain(da, 0.0f, 1.0f);
	M1.dc_b = constrain(db, 0.0f, 1.0f);
	M1.dc_c = constrain(dc, 0.0f, 1.0f);//限幅

	M1_PWM_A(M1.dc_a * PWM_ARR);
	M1_PWM_B(M1.dc_b * PWM_ARR);
	M1_PWM_C(M1.dc_c * PWM_ARR);
}

/* Clarke + Park变换: 两相电流 -> Id, Iq*/
void cal_IdIq(float current_a, float current_b, float angle_el, float *p_id, float *p_iq)
{
	float I_alpha = current_a;
	float I_beta = _1_SQRT3 * current_a + _2_SQRT3 * current_b;  /* Clarke变换 */

	float ct = cosf(angle_el);
	float st = sinf(angle_el);
	*p_id =  I_alpha * ct + I_beta * st;                          /* Park变换: d轴 */
	*p_iq = I_beta * ct - I_alpha * st;                           /* Park变换: q轴 */
}

/* 传感器校准: 电压矢量缓慢扫到270°拖转子对零(动摩擦<<静摩擦,必到位), 带电读零位并打印 */
void Check_Sensor(void)
{
	for (float a = _3PI_2 - PI; a < _3PI_2; a += 0.02f)
	{
		SetPhaseVoltage(0, 5, a);
		delay_ms(10);
	}
	SetPhaseVoltage(0, 5, _3PI_2);    /* 5V保持精对 */
	delay_ms(1000);
	M1_zero_elc_Angle = M1_electricAngle();
	SetPhaseVoltage(0, 0, _3PI_2);
	delay_ms(500);
}

/* FOC系统初始化: 电流环增益 → 速度环增益 → PWM(中心对齐) → ADC注入组 → 电流零飘 → 编码器 → 零位校准 */
void FOC_Init(float power)
{
	voltage_power_supply = power;
	CurrentLoop_Init();   /* 按main.c的R/L/ωc计算双电流环PI增益 */
	SpeedLoop_Init();     /* 按main.c的Kp/Ki设定速度环(输出=Iq命令) */
	PWM_Init();
	DRV_Fault_Init();   /* PC14 nFAULT输入, 先于Check_Sensor(校准期故障同样互锁) */
	AD_Init();
	CurrSense_Init(&Current_Sensor1);
	AS5600_Init();
	Check_Sensor();
}
