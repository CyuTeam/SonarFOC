/**
 * @file    DFOC.c
 * @brief   M1双电流环FOC: 逆Park+扇区法SVPWM调制, 编码器电角度,
 *          Id→0/Iq命令双电流环, 速度环级联; 电机参数集中在main.c
 */

#include "stm32f10x.h"
#include "DFOC.h"
#include "Serial.h"
#include "zerostore.h"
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
float M1_zero_elc_Angle = 0;            /* M1零电角度(Flash直读/校准值, 见FOC_Init零位来源优先级) */
float M1_Zero_Spread = 999.0f;          /* 最近一次校准ests三点圆极差(度; <10=可信, 入库门槛) */
uint8_t M1_Zero_FromFlash = 0;          /* 本次开机零位来源: 1=末页Flash直读 0=校准/常数(遥测) */
float M1_Iq_raw = 0;                    /* M1原始Iq电流(遥测) */
float M1_Id_raw = 0;                    /* M1原始Id电流(遥测) */
float M1_Uq = 0;                        /* M1当前输出Uq(V, 遥测) */
float M1_Vd = 0;                        /* M1当前输出Vd(V, Id闭环输出, 遥测) */

/* 双电流环PI: Iq环(命令电流)→Uq, Id环(目标0)→Vd压交叉耦合力矩角
   被控对象dq轴均为 R+sL 一阶系统; 教科书式零极点对消整定: Kp=L·ωc, Ki=R·ωc
   → 闭环≈带宽ωc的一阶环节。增益不在此硬编码,
   CurrentLoop_Init()按main.c参数区的R/L/ωc自动计算(换电机只改main.c) */
struct PI_S M1_ID_PI = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f};
struct PI_S M1_IQ_PI = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f};

/* 台架Iq命令限幅(A): 电流采样量程±1.65A(2A/V×3.3V), 留裕量 */
float IQ_LIMIT_BENCH = 1.2f;

/* 速度环PI: 级联在Iq环外, 输出=Iq命令(A), 增益main.c现场整定 */
struct PI_S M1_SPD_PI = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f};
float M1_Spd_rpm = 0;                   /* M1机械转速rpm(LPF后, 遥测) */
float M1_Spd_IqCmd = 0;                 /* 速度环输出Iq命令(A, 遥测; 方向已含M1_DIR折算) */

extern float M1_SPD_KP, M1_SPD_KI, M1_SPD_TF;   /* 速度环参数, 定义在main.c */
extern float M1_SPD_FF;                         /* 静摩擦前馈电流A, 定义在main.c */

extern int M1_PP , M1_DIR ;             /* M1极对数/方向, 定义在main.c */

/* PI控制器: SysTick实测Ts(9MHz), 积分/输出双重限幅(抗饱和);
   i_err_lim>0时积分支路误差钳位(P项看全误差)——速度环用, 防窜动暂态灌空积分 */
static float PI_Update(struct PI_S *p, float err)
{
	uint32_t ts_now = SysTick->VAL;
	float Ts = 1.0f/15000.0f;                        /* 默认标称控制周期 */
	float err_i = err;
	if (p->primed)
	{
		float dt = (float)((p->ts_last - ts_now) & 0xFFFFFF) / 9.0f * 1e-6f;
		if (dt > 1e-5f && dt < 0.01f) Ts = dt;       /* 合法范围才采用实测值 */
	}
	p->primed = 1;
	p->ts_last = ts_now;

	if (p->i_err_lim > 0.0f) err_i = constrain(err, -p->i_err_lim, p->i_err_lim);
	p->integ += p->Ki * Ts * err_i;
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

/* ============ 稳态摩擦自学习表("适", 2026-11-11) ============
   原理: 稳态恒速时加速度≈0, 速度环Iq命令(含FF)=克服全部阻力矩的电流
   (滑环摩擦+搅水+触点一体)——闭环自己把它算出来了, 不需要任何摩擦模型。
   判稳后把IqCmd低通进当前速度档, 前馈改查表(×FRIC_USE留余量给闭环,
   过补偿>100%会反向诱发黏滑); 正反转分列(滑环两方向摩擦可不同)。
   只存RAM不进Flash: 掉电清空回退常数FF——重装后新摩擦在工作点转几秒
   自动重学, 旧装配的错误值永不带入新装配(特性而非缺陷)。
   坐标: 表值经M1_DIR反折算回"目标方向坐标系", 查表值放回原FF位置,
   iq_raw符号结构零改动 */
#define FRIC_MIN_RPM     4.0f              /* 档位下限: 0速档无意义(静止Iq≠摩擦), 黏滑区交给kick */
#define FRIC_LEARN_RPM   2.0f              /* 学习门槛: 实测>此值即许可写表——!!须显著低于
                                              工作转速(5rpm): 初版=FRIC_MIN_RPM(4), 离5rpm太近,
                                              稳态噪声±2rpm频繁跌破4, 1s连续判稳永远凑不满→
                                              5rpm档永远学不到→每次0转恢复都空表重抽10次
                                              (2026-11-11六修) */
#define FRIC_STEP_RPM    2.0f              /* 档宽 */
#define FRIC_N           20                /* 档数: |rpm|∈[4,44] */
#define FRIC_USE         0.85f             /* 前馈使用比例 */
#define FRIC_STEADY_ERR  2.0f              /* 判稳: |转速误差|<此值 */
#define FRIC_STEADY_CNT  1000              /* 判稳持续节拍(×~1ms≈1s) */
#define FRIC_ALPHA       0.02f             /* 学习低通系数(~50ms收敛) */
static float   fric_pos[FRIC_N], fric_neg[FRIC_N];   /* 各档摩擦电流A(目标系, 带符号) */
static uint8_t fric_pos_ok[FRIC_N], fric_neg_ok[FRIC_N];
float M1_FF_Learned = 0;                   /* 遥测: 当前目标档学习值(0=空表回退常数FF) */
uint8_t M1_Fric_En = 1;                    /* 摩擦包总开关(串口F命令, 2026-11-14): 1=学习+查表
                                               +kick(默认现行为); 0=回退对照原版(不写表+FF恒回
                                               常数M1_SPD_FF+kick停用)=2026-11-11前行为, 掉电
                                               重启自动回1, 对照实验不污染默认交付 */

/* 最低速档(|4~6rpm|)学习值, kick幅度基准; 无数据返0 */
static float fric_lowest(float spd_ref_rpm)
{
	float a = fabsf(spd_ref_rpm);
	uint8_t idx = 0;
	if (a < FRIC_MIN_RPM || a >= FRIC_MIN_RPM + FRIC_N * FRIC_STEP_RPM) return 0.0f;
	idx = (uint8_t)((a - FRIC_MIN_RPM) / FRIC_STEP_RPM);
	if (spd_ref_rpm >= 0.0f) return fric_pos_ok[idx] ? fric_pos[idx] : 0.0f;
	return fric_neg_ok[idx] ? fric_neg[idx] : 0.0f;
}

/* ============ 起动助攻kick("避", 2026-11-11一修版) ============
   锁死(目标>3rpm且转速<1rpm持续200ms)→Iq脉冲推离静摩擦死区:
   幅度=最低速档学习值×KICK_MULT(空表用常数FF×同倍数兜底), 一次没推动
   下次×KICK_GROW递增封顶IQ限幅, 转起来重试计数归零。
   包络50ms升/100ms保持/150ms线性撤(撤出防回落死区)。叠加在速度环返回值
   上而非M1_Spd_IqCmd内: 绕过5A/s斜坡(kick要快升沿), 包络自带升降。 */
#define KICK_ARM_RPM     3.0f              /* 目标高于此才可能触发 */
#define KICK_STALL_RPM   1.0f              /* 实测转速低于此=锁死 */
#define KICK_TRIG_MS     200               /* 锁死持续触发(速度环节拍~1ms) */
#define KICK_RAMP_MS     50
#define KICK_HOLD_MS     100
#define KICK_FADE_MS     150
#define KICK_MULT        1.6f
#define KICK_GROW        1.3f
static float s_kick = 0;                   /* 当前kick叠加量A(速度环节拍更新, 两return点叠加) */
float M1_Kick_Amp = 0;                     /* 遥测: kick当前值 */
static float kick_amp = 0;                 /* 本轮kick幅度 */

static void M1_StickKick(float spd_ref_rpm)  /* 仅速度环PI节拍(~1ms)调用 */
{
	static uint16_t stall_cnt = 0;
	static uint16_t t_ms = 0;
	static uint8_t  active = 0, tries = 0;
	uint8_t stuck = (fabsf(spd_ref_rpm) > KICK_ARM_RPM) && (fabsf(M1_Spd_rpm) < KICK_STALL_RPM);

	if (!M1_Fric_En)   /* 回退对照(2026-11-14): kick整体停用; 状态全清防再使能残留旧包络 */
	{
		stall_cnt = 0; t_ms = 0; active = 0; tries = 0;
		s_kick = 0.0f; M1_Kick_Amp = 0;
		return;
	}

	if (!active)
	{
		if (stuck)
		{
			if (++stall_cnt >= KICK_TRIG_MS)
			{
				float base = fabsf(fric_lowest(spd_ref_rpm));
				float mult = KICK_MULT;
				uint8_t i;
				stall_cnt = 0; active = 1; t_ms = 0;
				if (base == 0.0f) base = fabsf(M1_SPD_FF);   /* 空表兜底 */
				for (i = 0; i < tries; i++) mult *= KICK_GROW;
				kick_amp = base * mult;
				if (kick_amp > IQ_LIMIT_BENCH) kick_amp = IQ_LIMIT_BENCH;
			}
		}
		else { stall_cnt = 0; tries = 0; }   /* 转起来了/目标撤了: 重试计数归零 */
		s_kick = 0.0f;
	}
	else
	{
		float env;
		if      (t_ms < KICK_RAMP_MS)                    env = (float)t_ms / KICK_RAMP_MS;
		else if (t_ms < KICK_RAMP_MS + KICK_HOLD_MS)     env = 1.0f;
		else if (t_ms < KICK_RAMP_MS + KICK_HOLD_MS + KICK_FADE_MS)
			env = 1.0f - (float)(t_ms - KICK_RAMP_MS - KICK_HOLD_MS) / KICK_FADE_MS;
		else { env = 0.0f; active = 0; tries++; if (!stuck) tries = 0; }
		s_kick = (float)M1_DIR * kick_amp * env * ((spd_ref_rpm > 0.0f) ? 1.0f : -1.0f);
		t_ms++;
	}
	M1_Kick_Amp = s_kick;
}

/* 速度环分频: 15分频执行(=1kHz@15kHz控制环, PI节拍=1ms)。
   2026-11-17定案: 主循环实为15kHz(pwm.c TIM2 72M/(2*2400)), 旧注释"3.1kHz控制环/3分频"
   是陈年错误——3分频下节拍实为0.2ms, 按拍数计数的时序全缩水5倍: 测速窗1.8ms(量化8rpm/LSB,
   10rpm目标在噪声里游泳)+kick触发40ms且stall判定被噪声穿透→低速黏滑窜动→零位小偏差下
   失锁正反馈→满电压疯转(-660rpm/Vd饱和, 11-17 V10实测CSV锤死)。改15恢复全部设计时序。
   注: PI的Ts走SysTick实测dt自适应, Kp/Ki手调值不受影响 */
#define SPD_DIV  15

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

	if (++div_cnt < SPD_DIV) return M1_Spd_IqCmd + s_kick;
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

			/* 摩擦前馈("适"): 优先查稳态自学习表(该速度档学习值×0.85),
			   空档回退常数FF(原行为); 同帧判稳学习——稳态IqCmd经M1_DIR
			   反折算低通进表(首次直取, 后续低通) */
			float ff;
			{
				float a = fabsf(spd_ref_rpm);
				static uint16_t steady_cnt = 0;
				static uint8_t  last_idx = 0xFF;
				float *tbl = (spd_ref_rpm >= 0.0f) ? fric_pos : fric_neg;
				uint8_t *okv = (spd_ref_rpm >= 0.0f) ? fric_pos_ok : fric_neg_ok;
				uint8_t idx = (a >= FRIC_MIN_RPM && a < FRIC_MIN_RPM + FRIC_N * FRIC_STEP_RPM)
				            ? (uint8_t)((a - FRIC_MIN_RPM) / FRIC_STEP_RPM) : 0xFF;

				if (M1_Fric_En && idx != 0xFF && okv[idx])
				{
					ff = tbl[idx] * FRIC_USE;
					M1_FF_Learned = tbl[idx];
				}
				else
				{
					ff = (spd_ref_rpm > 0.0f) ? M1_SPD_FF
					   : (spd_ref_rpm < 0.0f) ? -M1_SPD_FF : 0.0f;
					M1_FF_Learned = 0.0f;
				}

				/* 判稳学习: 误差小且转速已离开黏滑区, 持续1s才开始写表;
				   M1_Fric_En=0回退对照时不写表(表值冻结只读不进) */
				if (M1_Fric_En && idx != 0xFF
				    && fabsf(spd_ref_rpm - M1_Spd_rpm) < FRIC_STEADY_ERR
				    && fabsf(M1_Spd_rpm) > FRIC_LEARN_RPM)
				{
					if (last_idx != idx) { steady_cnt = 0; last_idx = idx; }
					if (++steady_cnt >= FRIC_STEADY_CNT)
					{
						float v = (float)M1_DIR * M1_Spd_IqCmd;   /* 反折算到目标系 */
						if (!okv[idx]) { tbl[idx] = v; okv[idx] = 1; }
						else tbl[idx] += FRIC_ALPHA * (v - tbl[idx]);
					}
				}
				else { steady_cnt = 0; last_idx = 0xFF; }
			}
			float iq_raw = (float)M1_DIR
			             * constrain(PI_Update(&M1_SPD_PI, spd_ref_rpm - M1_Spd_rpm) + ff,
			                         -IQ_LIMIT_BENCH, IQ_LIMIT_BENCH);

			/* Iq命令斜坡5A/s(只防大冲击, 不干扰环路动态; 11-16试过2A/s=大Kp下
			   环路翻摆穿越0.19A破摩区要0.1~0.3s, 命令挪动期电机干停=一停一停, 已回5) */
			float iq_step = 5.0f * dt_tick;
			M1_Spd_IqCmd += constrain(iq_raw - M1_Spd_IqCmd, -iq_step, iq_step);

			/* 起动助攻节拍推进("避"): 更新s_kick, 下方return叠加(绕过斜坡) */
			M1_StickKick(spd_ref_rpm);
		}
	}
	if (hist_fill < SPD_WIN_TICKS) hist_fill++;
	cnt_hist[hist_idx] = M1_count;
	ts_hist[hist_idx] = ts_now;
	hist_idx = (hist_idx + 1) % SPD_WIN_TICKS;
	ts_tick_last = ts_now;
	return M1_Spd_IqCmd + s_kick;
}

/* 速度环增益设定(现场整定) */
void SpeedLoop_Init(void)
{
	M1_SPD_PI.Kp = M1_SPD_KP;
	M1_SPD_PI.Ki = M1_SPD_KI;
	M1_SPD_PI.out_max = IQ_LIMIT_BENCH;   /* 输出=Iq命令, 压在台架电流限幅内 */
	M1_SPD_PI.i_err_lim = 25.0f;          /* 积分误差钳位±25rpm: 窜动过冲(err到-100)不进积分,
	                                         防积分被灌空→命令翻正成刹车→复冻→kick反复踹 */
}

/* 电机使能: DRV EN高有效上电即拉高; 脚位随板版(pwm.h M1_BOARD_V2): 改版板=PA2, 旧板=PA8 */
void Motor_en(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
#if M1_BOARD_V2
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
#else
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
#endif
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);

#if M1_BOARD_V2
	GPIO_SetBits(GPIOA, GPIO_Pin_2);
#else
	GPIO_SetBits(GPIOA, GPIO_Pin_8);
#endif
}

/* ---- DRV故障输入: nFAULT(PC14, 仅改版板有此脚, 低有效) ---- */
uint8_t M1_DRV_Fault = 0;           /* 1=DRV故障互锁中(遥测; 期间三相占空比恒0=零矢量); 旧板恒0 */

#if M1_BOARD_V2
#define DRV_FAULT_ACTIVE_LOW  1     /* 1=nFAULT低有效(栅驱惯例, DRV830x等); 高有效改0 */
#define FAULT_DB_TICKS        31    /* 翻转去抖: 31周期×~3.1kHz≈10ms, 滤振铃与上电暂态 */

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
#else
/* 旧板无nFAULT(PC14悬空/他用): 初始化与轮询空操作, M1_DRV_Fault恒0
   ——遥测fault列恒0, 不误触发三相占空比互锁 */
void DRV_Fault_Init(void) {}
void DRV_Fault_Poll(void) {}
#endif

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

/* 传感器校准(2026-11-16 v3: 三点对齐标定): 对齐矢量a=0/120/240°(φ=a+90),
   转子d对齐φ时electricAngle应读φ——每点 zero_est = 原始电角读数 − φ, 平均定零。
   沿革: 慢扫(v1)在新电机湿端静摩擦下stick-slip错~100°; 90°snap往返(v2)冷起动
   跟步不稳错~176°(两法每boot错量各不同=拖到某位置读count的捕获法全不可靠);
   而MODE5三点对齐法两boot独立解出真零偏131°/125°互证<±6°——真零偏是电机常数,
   本法直接测它。1.2s保持+120°步进+保持期连续轮询=两轮MODE5实测跟步的组合;
   同侧逼近死区滞后~13°残留(力矩cos13°=97%, 方向不受影响) */
void Check_Sensor(void)
{
	static const float a_pts[3] = { 0.0f, 2.0f * PI / 3.0f, 4.0f * PI / 3.0f };
	float est[3];
	int i, len;
	static char zline[64];   /* static: 发送跨函数返回, 栈buffer会被后续调用覆写成乱码 */
#define CS_HOLD()  do { uint16_t t; for (t = 0; t < 1200; t += 5) { (void)M1_electricAngle(); delay_ms(5); } } while (0)

	M1_zero_elc_Angle = 0;    /* 标定期零偏清零: e读数=mech×PP×DIR原始值 */
	for (i = 0; i < 3; i++)
	{
		SetPhaseVoltage(0, 5, a_pts[i]);
		CS_HOLD();
		est[i] = M1_electricAngle() * (180.0f / PI) - (a_pts[i] * (180.0f / PI) + 90.0f);
		while (est[i] > 180.0f)  est[i] -= 360.0f;
		while (est[i] <= -180.0f) est[i] += 360.0f;
	}

	M1_zero_elc_Angle = normalizeAngle((est[0] + est[1] + est[2]) / 3.0f * (PI / 180.0f));

	/* 三点圆极差=可信度直读: 排序后最大空档的补角。不能用平面max-min——ests各自
	   折到±180°, 真散布20°跨±180°时会虚报340°(2026-11-18入库门槛用它) */
	{
		float x1 = est[0], x2 = est[1], x3 = est[2], t;
		float g1, g2, g3, gmax;
		if (x1 > x2) { t = x1; x1 = x2; x2 = t; }
		if (x2 > x3) { t = x2; x2 = x3; x3 = t; }
		if (x1 > x2) { t = x1; x1 = x2; x2 = t; }
		g1 = x2 - x1;  g2 = x3 - x2;  g3 = 360.0f - (x3 - x1);
		gmax = (g1 > g2) ? g1 : g2;
		if (gmax < g3) gmax = g3;
		M1_Zero_Spread = 360.0f - gmax;
	}

	SetPhaseVoltage(0, 0, 0);
	delay_ms(200);

	len = sprintf(zline, "# zero v3: ests=%.0f/%.0f/%.0f zero=%.1f spread=%.1f deg\n",
	              (double)est[0], (double)est[1], (double)est[2],
	              (double)(M1_zero_elc_Angle * 180.0f / PI), (double)M1_Zero_Spread);
	Serial_SendBuf((uint8_t *)zline, len);
}

/* ============ 零位校准+自动入库(2026-11-18) ============
   校准后三点互差<10°(既有可信判据)才写末页Flash——防把垃圾值固化进去;
   离散大只打印不入库(下次开机自动回退: Flash有效用Flash/空则常数或重校)。
   擦写前提: 三相CCR已归零(F1擦页20~40ms取指停摆, PWM冻结在零矢量才安全);
   调用点(FOC_Init零位分支/串口'zc'服务)都满足——开机路径TIM2中断未开,
   运行路径服务函数先清目标+清积分器+归零CCR。 */
static void ZeroCal_RunAndStore(void)
{
	static char sline[96];   /* fallback行长(~76字符)超64, 放宽 */
	int len;

	Check_Sensor();   /* 内部打印"# zero v3"行(含spread), 电机被拖三点~4s */

	if (M1_Zero_Spread <= 10.0f)
	{
		uint8_t ok;
		M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);   /* 擦写前三相归零CCR(Check_Sensor结尾停在共模50%) */
		delay_ms(1);
		ok = ZeroStore_Write(M1_zero_elc_Angle * (180.0f / PI), M1_Zero_Spread);
		len = sprintf(sline, "# zero: %s flash %.1fdeg spread=%.1f\n",
		              ok ? "stored->" : "WRITE FAIL(ram only)",
		              (double)(M1_zero_elc_Angle * 180.0f / PI), (double)M1_Zero_Spread);
	}
	else
	{
		/* 离散大=校准不可信: 不入库(下次开机自动重试); 若常数>0则应急回退常数
		   (2026-11-17定案的已知好值, 比离散值安全), 0=保留本次校准值用 */
		extern float M1_ZERO_CONST;
		if (M1_ZERO_CONST > 0.0f)
		{
			M1_zero_elc_Angle = M1_ZERO_CONST * PI / 180.0f;
			len = sprintf(sline, "# zero: spread=%.1f>10deg NOT stored, fallback ZERO_CONST=%.1f (zc retry)\n",
			              (double)M1_Zero_Spread, (double)M1_ZERO_CONST);
		}
		else
		{
			len = sprintf(sline, "# zero: spread=%.1f>10deg NOT stored, using cal value (power-cycle & recal)\n",
			              (double)M1_Zero_Spread);
		}
	}
	Serial_SendBuf((uint8_t *)sline, len);
}

/* 串口'zc'重校服务(Serial.c置M1_ReCal_Req, 主循环消费; 阻塞~5s):
   先安全停机(目标清零+各级积分器清+零矢量)再校准入库, 返回后控制自然续跑
   (PI的Ts有SysTick实测dt合法性窗, 5s间隙自动按标称Ts重启, 不需善后) */
volatile uint8_t M1_ReCal_Req = 0;

void M1_Zero_ReCal_Service(void)
{
	extern float M1_Spd_Cmd;
	if (!M1_ReCal_Req) return;
	M1_ReCal_Req = 0;

	M1_Spd_Cmd = 0.0f;                                  /* 目标归零(命令层) */
	M1_SPD_PI.integ = 0.0f;  M1_Spd_IqCmd = 0.0f;       /* 清各级积分器(与0速撤PWM沿同款) */
	M1_IQ_PI.integ = 0.0f;   M1_ID_PI.integ = 0.0f;
	M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);              /* 零矢量停机(短路制动) */
	ZeroCal_RunAndStore();
}

/* FOC系统初始化: 电流环增益 → 速度环增益 → PWM(中心对齐) → ADC注入组 → 电流零飘 → 编码器 → 零位校准
   M1_Skip_Cal=1时跳过零位校准(MODE4开环: 不闭环不用零位, 免上电三点对齐震两下) */
uint8_t M1_Skip_Cal = 0;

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
	/* 零位来源优先级(2026-11-18二修): ①末页Flash记录(zerostore, 直读不震)
	   ②Flash空=首次烧录→立即v3三点校准+达标自动入库(不等zc——首烧只震这一次,
	   之后开机永远走①)。M1_ZERO_CONST不再参与开机优先级, 只当校准离散>10°
	   时的应急回退(ZeroCal_RunAndStore内)。M1_Skip_Cal(MODE4开环)=零位恒0不用。
	   !!重装(动过磁铁/编码器)后Flash值作废: 串口'zc'重校一次即刷新入库!!
	   !!改main.c的ZERO_CONST会被Flash记录掩盖属正常; 要让手动值生效须'zc'
	   重校入库或调试器ZeroStore_ErasePage清掉末页!! */
	{
		struct ZeroRec zr;
		static char zline[72];
		int len;
		if (M1_Skip_Cal)
		{
			/* 开环/纯Flash测试: 零位不用, 恒0(原行为; 不校准也不写Flash) */
		}
		else if (ZeroStore_Read(&zr))
		{
			M1_zero_elc_Angle = (float)zr.zero_d10 * 0.1f * (PI / 180.0f);
			M1_Zero_FromFlash = 1;
			len = sprintf(zline, "# zero: flash %.1fdeg spread=%.1f boots=%u (no cal)\n",
			              (double)((float)zr.zero_d10 * 0.1f),
			              (double)((float)zr.spread_d10 * 0.1f), (unsigned)zr.boots);
			Serial_SendBuf((uint8_t *)zline, len);
		}
		else
			ZeroCal_RunAndStore();   /* 首次烧录(末页空): 立即校准+自动入库 */
	}
}
