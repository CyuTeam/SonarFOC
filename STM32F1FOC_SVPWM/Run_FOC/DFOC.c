/**
 * @file    DFOC.c
 * @brief   M1双电流环FOC: 逆Park+扇区法SVPWM调制, 编码器电角度,
 *          Id→0/Iq命令双电流环, 速度环级联; 电机参数集中在main.c
 */

#include "stm32f10x.h"
#include "DFOC.h"
#include "Serial.h"
#include "TIM.h"      /* TIM2_Flag: fi拖动循环节拍(同主环消费方式) */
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
struct PI_S M1_ID_PI = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f};
struct PI_S M1_IQ_PI = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f};

/* 台架Iq命令限幅(A): 电流采样量程±1.65A(2A/V×3.3V), 留裕量;
   11-28 1.2->1.5: 滑环重装摩擦变大, gt顶档Kp出力已钳1.2A仍0圈带不动,
   破摩需要更高电流命令; 实际电流仍被UQ_LIMIT_BENCH(8V)/R(5.6Ω)≈1.43A物理
   封顶(1.5A命令在电压天花板处饱和, 电流环积分器钳在out_max有界), 采样不削顶 */
float IQ_LIMIT_BENCH = 1.5f;

/* 速度环PI: 级联在Iq环外, 输出=Iq命令(A), 增益main.c现场整定 */
struct PI_S M1_SPD_PI = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0.0f};
float M1_Spd_rpm = 0;                   /* M1机械转速rpm(α-β观测器估计, 遥测) */
float M1_Spd_IqCmd = 0;                 /* 速度环输出Iq命令(A, 遥测; 方向已含M1_DIR折算) */

extern float M1_SPD_KP, M1_SPD_KI;      /* 速度环参数, 定义在main.c */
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

	/* 钳位累积(2026-11-27晚回退): 11-27白天试的"条件积分冻结"(|err|>带整步
	   不进不出)有致命缺陷——超速后积分冻在高位永不退绕, P项恰好抵着它, 平衡
	   点锁死在目标上方(gt台架实测: 目标5rpm稳转在~16rpm=冻结积分平衡点,
	   0.036×(16-5)≈0.4A对上)。钳位版双向都能纠偏(超速时照常退绕), 抗饱和
	   由err钳位(限积分速率)+integ钳位(限幅度)两层承担, 11-16起在役。 */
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
uint8_t M1_Fric_En = 0;                    /* 摩擦包总开关(串口F命令, 2026-11-14): 1=学习+查表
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

/* ============ 角度纹波前馈表("匀", 2026-12-16二版) ============
   目标: 10rpm圈内±5.5rpm@≈2.4Hz纹波(慢点沿count轴等距~290count=14周期/圈=
   2×PP齿槽/滑环纹波力矩, 12-16台架CSV两整圈同角逐点复现=锁角度确定性扰动);
   PI在2.4Hz开环增益不够压平(慢点IqCmd顶0.116A/高点0.055A, 相位对幅度差一倍),
   抬Kp撞摆锤天花板(11-24实录)——周期扰动按内模原理须把扰动模型(按角度索引的
   表)放进环里。128bin×32count正反转双列RAM表, 每圈重访一次=迭代学习; 不进
   Flash掉电重学(齿槽/滑环装配误差逐台不同且磨损温漂随时变, 每台自己长自己,
   空表全0=纯PI+FF原形, 量产零产线步骤); 14周期/圈下每周期约9bin, 楼梯台阶
   被机械惯量低通抹平无需插值; 表按目标符号分列(纹波力矩随方向翻号, 稳态时
   实际转向与目标同号, 应用/学习同选, 换向暂态被门挡在门外)。
   !!一版教训(12-16台架实录"抽的更大了": 0→38rpm猎振+Uq负顶刹车+同count连
   行失速+跳冲52rpm尖峰): 一版学习律 tbl[bin]+=μ·err·dt 直接学速度误差,
   两处致命——
   ①积分器相位: 速度=力矩的积分, bin B注入的修正电流改变B之后所有bin的err
     (积分有下游记忆), 学习律把下游被推移的err算在下游bin自己头上→每圈错上
     加错越学越猛, 直到|err|>8学习门关死, 表冻在毒值继续注入=持续猎振;
     收敛要求被学量与控制量同相(±90°内), 速度对力矩恒−90°+下游记忆, 正实
     增益μ怎么取都发散——结构错非参数错。低频分量(每圈1~2次慢摆)经1/s放大
     增益∝1/f学得最凶, 猎振主体正是慢摆非14次纹波;
   ②缝上DC台阶: 每圈wrap全表减均值, 慢的圈err系统性为正→学到一圈正均值(可
     0.1A级)→wrap瞬间应用电流整体跳−均值=在0/4095缝上撤掉几乎全部摩擦电流
     →失速→PI+表再加速→一圈一失速的周期性失速-跳冲。
   二版学习律(物理: 转矩∝加速度=d(err)/dt, 差分恰好对消积分器):
     每个bin访问取入口/出口两个err采样, Δtbl = MUA·(err出口−err入口)/驻留s
     ——①与力矩同相(下游记忆在差分中相消: 上游注入对入口/出口同推, 差只留
     本bin净力矩), 收敛律成立; ②天然免疫DC与低频(DC的Δerr=0学不进表),
     免demean免缝上台阶; ③MUA按"每圈吃掉~1/3误差"定标(台架数据: IqCmd纹波
     ±0.06A ↔ 加速度±83rpm/s → MUA·Kt/J≈0.4), 几何收敛~5圈87%;
     观测器滞后@2.4Hz≈15°+半bin≈20°共~35°仍在收敛域内(等效学习率×cos35°)。
   保险: 单次访问钳±0.02A(一版单次可充0.12A)+单bin钳±0.12A(稳态表幅~0.06A
   2×余量)+圈缝自愈——整圈无一次有效学习(门全关/失速/反转)=坏表嫌疑, 表减
   半, 毒表5圈内自动归零回纯PI; 学好后每圈微调跟踪磨损温漂(停转不产生wrap,
   好表不会被停机误杀)。
   学习门: 转向与目标同号且|实测|>2rpm(起步斜坡/kick推离/猎振反转期不学)
   +bin两端|err|<8(挡换档/大暂态; fric的|err|<2紧门被纹波击穿的教训在加速
   度律下两端采样已够松)+驻留<0.3s(失速爬行bin不算, 4rpm驻留117ms)+kick静默。
   应用门: 使能+转向对+|实测|>2; 注入与ff同链过±1.5A钳与5A/s斜坡(修正±0.06A
   量级, 最大斜率0.9A/s<<5A/s, 斜坡对小信号透明)。换速度档表照用(纹波力矩是
   角度函数, 几乎不随转速变); 位置模式级联同受益; W1/W0串口开关做对照(默认1,
   W0=学习冻结+应用旁路, 表保留RAM)。台架判读: 收敛过慢(>10圈)→MUA×2;
   逐圈交替放大→MUA减半; 纹波平后fric的1s判稳门能攒满→10rpm档速度摩擦学习
   解锁(附赠)。
   12-16台架二版实录: 无跑飞(无负压刹车/无38rpm风暴, 差分律表值受钳)但未好转——
   新增微失速(0.2~1.4rpm@原平滑角度3725/3785/49)即黏滑被放大: ①应用门|spd|>2
   硬切表电流=失速沿上反复砍去/恢复±0.1A级电流=自带bang-bang泵; ②静摩擦是位
   置约束非力矩, 失速段加速度与电流解耦(该bin学不进), 挣脱后的滑动bin学到
   −电流="失速后刹车"图样→下次进黏区更深。定案: 学习律结构错第二次(v1积分器
   相位/v2约束解耦), 反应型表停进, 默认改关(W1退居opt-in); 先按12-15备忘重跑
   gt(Flash增益仍是旧测速路径下整定的, "2.4Hz环路增益不足"的根治项), gt后按
   残余纹波数据再定表存废/改型(模仿型候选: 回放每bin平均补偿电流, 只在健康
   速带内学, 不做反应门——届时对着数据设计, 不再盲上)。 */
#define FF_ANG_N       128                /* bin数: 4096/128=32count/bin */
#define FF_ANG_MAX     0.12f              /* 单bin钳位A: 稳态表幅~0.06A, 2×余量; 怪台份只少补不乱补 */
#define FF_ANG_MUA     2.5e-4f            /* 学习率A/(rpm/s): ×Kt/J≈0.4=每圈吃~1/3误差(定标见块首) */
#define FF_ANG_DV      0.02f              /* 单次访问更新钳A: 单圈单bin最多长这么多 */
#define FF_ANG_ERR_MAX 8.0f               /* 学习门: bin两端|err|均<此才学(挡换档/大暂态) */
#define FF_ANG_DW_MAX  0.3f               /* bin驻留上限s: 超出=失速/爬行bin不学(4rpm驻留117ms) */
static float ff_ang_pos[FF_ANG_N], ff_ang_neg[FF_ANG_N];  /* 各bin修正电流A(count系, 正反转分列) */
float    M1_FF_Ang = 0;                   /* 遥测: 当前bin应用值A */
uint8_t  M1_FF_Ang_En = 0;                /* 总开关(串口W命令): 0=冻结+旁路(默认, 12-16台架二版后定——反应型表在黏滑边缘放大抽动, 表退居opt-in); 1=学习+应用 */

/* 角度纹波前馈一步(二版): bin访问差分学习 + 圈缝自愈 + 查表返回应用值(A, count系)。
   仅速度环节拍调用; err=与PI同一误差(目标−实测rpm), dt=同环实测拍时;
   bin=M1_count>>5(32count/bin) */
static float M1_AngFF_Step(float spd_ref_rpm, float err, float dt)
{
	static uint16_t cnt_prev = 0, last_bin = 0;
	static uint8_t  primed = 0, rev_learn = 0;   /* rev_learn=本圈发生过有效学习 */
	static float    err_entry = 0, err_last = 0, dwell = 0;
	float *tbl = (spd_ref_rpm >= 0.0f) ? ff_ang_pos : ff_ang_neg;
	uint16_t bin = (uint16_t)(M1_count >> 5);
	uint8_t  dir_ok = (spd_ref_rpm > 0.0f) ? (uint8_t)(M1_Spd_rpm > 2.0f)
	             : (spd_ref_rpm < 0.0f) ? (uint8_t)(M1_Spd_rpm < -2.0f) : 0;

	if (!primed)   /* 首拍只建基准: 免假wrap/假访问 */
	{
		cnt_prev = M1_count; last_bin = bin; primed = 1;
		err_entry = err_last = err; dwell = 0.0f;
	}
	else if (bin != last_bin)   /* bin切换: 结算上一访问的学习更新 */
	{
		if (M1_FF_Ang_En && dir_ok && M1_Kick_Amp == 0.0f
		    && fabsf(err_entry) < FF_ANG_ERR_MAX && fabsf(err_last) < FF_ANG_ERR_MAX
		    && dwell > 1e-3f && dwell < FF_ANG_DW_MAX)
		{
			float acc = (err_last - err_entry) / dwell;   /* rpm/s=力矩同相量(差分对消积分器, 见块首) */
			float dv  = constrain(FF_ANG_MUA * acc, -FF_ANG_DV, FF_ANG_DV);
			tbl[last_bin] = constrain(tbl[last_bin] + dv, -FF_ANG_MAX, FF_ANG_MAX);
			rev_learn = 1;
		}
		/* 圈缝(±2048内小步不算): 整圈没学成一次→坏表嫌疑, 减半自愈 */
		{
			int d = (int)M1_count - (int)cnt_prev;
			if (d > 2048 || d < -2048)
			{
				if (!rev_learn)
				{
					uint8_t i;
					for (i = 0; i < FF_ANG_N; i++) tbl[i] *= 0.5f;
				}
				rev_learn = 0;
			}
		}
		err_entry = err; dwell = 0.0f; last_bin = bin;
	}
	dwell += dt;
	cnt_prev = M1_count;
	err_last = err;

	if (!M1_FF_Ang_En || !dir_ok) { M1_FF_Ang = 0; return 0.0f; }   /* W0对照/转向不符: 旁路 */
	M1_FF_Ang = tbl[bin];
	return M1_FF_Ang;
}

/* ============ 开环摩擦自辨识("fi"命令, 2026-11-24) ============
   背景: 判稳学习门(|err|<2rpm持续~1s)在黏滑态永不满足——匀速是学习的产出而非
   前提, 参数不对时升速也匀不了(11-24实测定论)→表恒空→常数FF欠补, 自举死锁。
   本法反转前提, 不依赖闭环匀速: 双电流环挂在"自带斜坡的驱动相量系"上恒流拖动
   (开环速度+闭环电流), 转子以负载角δ落后跟随; 恒速下转子系Iq=I·cosδ=
   克服全部阻力的摩擦电流, 与δ无关, 无负载角偏差——把"开环能匀转"严格化成测量。
   转速只做事后核验(窗口平均转速/方向/失步污染占比), 全程不进任何稳态条件。
   流程: 4档(5/10/15/20rpm)×双向, 每档settle建随+hold取均值; 拖动电流自适应:
   下一档1.5×上档实测摩擦起步, 失步/失速×1.4升档重试(≤4次, 顶0.9A)。
   坐标: 写表值v=M1_DIR×iq_转子系(目标系, 与判稳学习同构)。
   期限: 表只进RAM不进Flash(掉电清空回退常数FF, 旧装配错误值永不带入新装配,
   哲学同判稳学习); 整段阻塞~15s(探头双向各转数秒, 末尾短路制动), zp同款
   "ISR置标志+主循环消费", TIM2_Flag由本服务内循环消费, 遥测暂停无害。
   附带自检: 电零位/DIR坏→拖动失步→全FAIL, fail=8即帧错信号(先跑MODE5)。 */
volatile uint8_t M1_Fric_ID_Req = 0;   /* USART1 ISR置1(fi命令), M1_Fric_ID_Service消费 */

#define FI_N_GEAR       4
static const float fi_gears[FI_N_GEAR] = {5.0f, 10.0f, 15.0f, 20.0f};
#define FI_SETTLE0_S    0.6f    /* 首点从静止起拖的建随窗口 */
#define FI_SETTLE_S     0.4f    /* 档间变速建随 */
#define FI_SETTLE_REV_S 0.8f    /* 顶部换向过渡(负载角扫过±180°再捕获) */
#define FI_HOLD_S       1.2f    /* 取数窗口 */
#define FI_IQ_MIN       0.20f   /* 拖动电流起步下限A */
#define FI_IQ_MAX       0.90f   /* 升档上限(留电流采样量程余量) */
#define FI_RETRY_MAX    4
#define FI_SLIP_RAD     1.396f  /* 瞬时负载角超此(~80°)=失步污染样本 */
#define FI_TAINT_FRAC   0.05f   /* 污染时比超5%=该次作废(升档重试) */
#define FI_RPM_LO       0.5f    /* 核验: hold段平均转速∈[0.5,1.6]×档速且方向对 */
#define FI_RPM_HI       1.6f

/* 单点拖动: s=电角系行进符号(=M1_DIR×方向d), 档速rpm, 拖动电流iq_drv;
   返回1=有效(*p_fric=目标系摩擦电流A, *p_deg=平均负载角度) */
static uint8_t fi_drag(float s, float gear_rpm, float iq_drv, float settle_s,
                       float *p_fric, float *p_deg)
{
	float we = gear_rpm * (2.0f * PI / 60.0f) * (float)M1_PP;   /* 电角速度rad/s */
	float ang_d, uq_o = 0.0f, vd_o = 0.0f, id_df, iq_df, id_r, iq_r;
	float t_el = 0.0f, sum_v = 0.0f, sum_t = 0.0f, taint_t = 0.0f, sum_d = 0.0f;
	uint32_t ts_last = SysTick->VAL;
	uint16_t cnt0 = 0;
	uint8_t in_hold = 0;

	ang_d = M1_electricAngle();   /* 相量从转子当前电角起步: 励磁无突跳 */
	while (t_el < settle_s + FI_HOLD_S)
	{
		float dt, th_r, dlt;
		if (!TIM2_Flag) continue;
		TIM2_Flag = 0;
		{
			uint32_t ts_now = SysTick->VAL;
			dt = (float)((ts_last - ts_now) & 0xFFFFFF) / 9.0f * 1e-6f;
			ts_last = ts_now;
			if (dt <= 1e-5f || dt > 1e-3f) dt = 6.67e-5f;   /* SysTick护栏: 名义15kHz */
		}
		t_el += dt;

		/* 输出上周期电压 → 推进相量 → 采集 → 驱动系电流环算下周期(节拍同主环) */
		SetPhaseVoltage(vd_o, uq_o, ang_d);
		ang_d = normalizeAngle(ang_d + s * we * dt);
		th_r = M1_electricAngle();               /* 1次I2C: 刷新M1_count+转子电角 */
		GetPhaseCurrent(&Current_Sensor1);
		/* 驱动系Park+双电流环: 把(0, s·iq_drv)钉在相量系(恒流拖动); PI_Update
		   用现成电流环(增益/限幅/抗饱和全套白拿), 帧错时此处先失步 */
		cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, ang_d, &id_df, &iq_df);
		vd_o = PI_Update(&M1_ID_PI, 0.0f - id_df);
		uq_o = PI_Update(&M1_IQ_PI, s * iq_drv - iq_df);
		/* 转子系Park: iq_r=真实出力电流(负载角已折入), 目标系坐标v */
		cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, th_r, &id_r, &iq_r);

		if (!in_hold && t_el >= settle_s) { in_hold = 1; cnt0 = M1_count; }
		if (in_hold)
		{
			dlt = ang_d - th_r;
			while (dlt > PI)  dlt -= 2.0f * PI;
			while (dlt < -PI) dlt += 2.0f * PI;
			if (fabsf(dlt) < FI_SLIP_RAD)
			{ sum_v += (float)M1_DIR * iq_r * dt; sum_t += dt; sum_d += fabsf(dlt) * dt; }
			else taint_t += dt;
		}
	}

	/* 事后核验(不依赖匀速, 只查"确实在按档速方向转且没失步"):
	   方向: 电角行进s ↔ count方向 = s·M1_DIR(=目标方向d) */
	{
		int dc = (int)M1_count - (int)cnt0;
		float rpm, fric;
		if (dc > 2048) dc -= 4096; else if (dc < -2048) dc += 4096;
		rpm = (float)dc * (60.0f / 4096.0f) / FI_HOLD_S;
		fric = (sum_t > 1e-3f) ? sum_v / sum_t : 0.0f;
		if (sum_t < 0.6f * FI_HOLD_S
		    || taint_t > FI_TAINT_FRAC * FI_HOLD_S
		    || rpm * s * (float)M1_DIR <= 0.0f
		    || fabsf(rpm) < FI_RPM_LO * gear_rpm || fabsf(rpm) > FI_RPM_HI * gear_rpm
		    || fric * s * (float)M1_DIR < 0.03f)
			return 0;
		*p_fric = fric;
		*p_deg = sum_d / sum_t * (180.0f / PI);
		return 1;
	}
}

/* 单档辨识(含升档重试): 返回1=写表成功; *p_I穿始终携带下一档起步电流
   (成功=1.5×实测摩擦, 失败=升档值——重摩擦趋势带到下一档) */
static uint8_t fi_point(int dir, float gear_rpm, float settle_s, float *p_I, uint8_t idx)
{
	static char pline[72];
	float s = (float)M1_DIR * (float)dir;
	float *tbl = (dir > 0) ? fric_pos : fric_neg;
	uint8_t *okv = (dir > 0) ? fric_pos_ok : fric_neg_ok;
	float iq_try = *p_I, fric = 0.0f, deg = 0.0f;
	uint8_t ok = 0;
	int att, len;

	for (att = 0; att < FI_RETRY_MAX; att++)
	{
		if (fi_drag(s, gear_rpm, iq_try, settle_s, &fric, &deg)) { ok = 1; break; }
		iq_try = (iq_try * 1.4f >= FI_IQ_MAX) ? FI_IQ_MAX : iq_try * 1.4f;
		*p_I = iq_try;
	}
	if (ok)
	{
		tbl[idx] = fric; okv[idx] = 1;
		*p_I = constrain(1.5f * fabsf(fric), FI_IQ_MIN, FI_IQ_MAX);
	}
	len = sprintf(pline, "# fi: %s%.0frpm I=%.2f F=%.3fA d=%.0fdeg %s\n",
	              (dir > 0) ? "+" : "-", (double)gear_rpm, (double)iq_try,
	              (double)fric, (double)deg, ok ? "ok" : "FAIL");
	Serial_SendFrameBuf((uint8_t *)pline, (uint16_t)len);
	return ok;
}

/* fi主循环服务: 消费M1_Fric_ID_Req, 正向5→20再反向20→5, 末尾制动+恢复态 */
void M1_Fric_ID_Service(void)
{
	static char sline[112];
	static const uint8_t gidx[FI_N_GEAR] = {0, 3, 5, 8};   /* 档速→表档: (rpm-4)/2 */
	float cur_I;
	int i, len, nfail = 0;

	if (!M1_Fric_ID_Req) return;
	M1_Fric_ID_Req = 0;
	if (M1_DRV_Fault)
	{
		Serial_SendFrame("# fi: ABORT drv-fault\n");
		return;
	}

	cur_I = constrain(1.5f * fabsf(M1_SPD_FF), FI_IQ_MIN, FI_IQ_MAX);
	for (i = 0; i < FI_N_GEAR; i++)          /* 正向 5→20(首点从静止建随) */
		if (!fi_point(1, fi_gears[i], (i == 0) ? FI_SETTLE0_S : FI_SETTLE_S, &cur_I, gidx[i]))
			nfail++;
	for (i = FI_N_GEAR - 1; i >= 0; i--)     /* 反向 20→5(顶部换向长建随) */
		if (!fi_point(-1, fi_gears[i], (i == FI_N_GEAR - 1) ? FI_SETTLE_REV_S : FI_SETTLE_S, &cur_I, gidx[i]))
			nfail++;

	/* 收尾: 撤励→短路制动300ms( zp同款, 持续读角度喂AS5600滤波)→清PI/遥测恢复态 */
	SetPhaseVoltage(0, 0.0f, 0.0f);
	M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);
	{
		uint16_t t;
		for (t = 0; t < 300; t += 5) { (void)M1_electricAngle(); delay_ms(5); }
	}
	M1_ID_PI.integ = 0.0f;  M1_ID_PI.primed = 0;
	M1_IQ_PI.integ = 0.0f;  M1_IQ_PI.primed = 0;
	M1_SPD_PI.integ = 0.0f; M1_SPD_PI.primed = 0;
	M1_Spd_IqCmd = 0.0f;    M1_Spd_rpm = 0.0f;

	len = sprintf(sline, "# fi: done fail=%d pos=%.2f/%.2f/%.2f/%.2f neg=%.2f/%.2f/%.2f/%.2f%s\n",
	              nfail,
	              (double)fric_pos[0], (double)fric_pos[3], (double)fric_pos[5], (double)fric_pos[8],
	              (double)fric_neg[0], (double)fric_neg[3], (double)fric_neg[5], (double)fric_neg[8],
	              M1_Fric_En ? "" : " (fric=0: FF/kick OFF)");
	Serial_SendFrameBuf((uint8_t *)sline, (uint16_t)len);
}

static void M1_SpdObs_Seed(float rpm_seed);   /* 前向声明: 观测器重播种, 定义在M1_SpdLoop前 */

/* ============ 命令档自动辨识钩("即装即用", 2026-11-24二) ============
   首次收到某档速度命令(该档表空且本上电未尝试)→先开环拖~2s测该档摩擦→
   热交接回闭环, 不停机: 速度环按"当前转速≈档速"预置(积分器清零重入,
   IqCmd从0按5A/s斜坡爬回FF≈摩擦, 缺口~26ms可忽略), 电流环积分器保留
   (拖动末帧驱动系≈转子系, 电压连续), FF下一拍即走新学值。
   失败不自动重试(记"试过"标志, 免失步电机反复抽动)——手动fi仍可全档重测。
   门控: M1_Fric_En=0(F0回退对照)不触发; |目标|∈[4,44)rpm才有表档,
   档外速度(<4rpm黏滑区/超44)照旧常数FF+kick; 位置模式由main.c侧过滤。 */
static uint8_t auto_done_pos[FRIC_N], auto_done_neg[FRIC_N];

uint8_t M1_Fric_AutoID_Hook(float spd_target)
{
	float a = fabsf(spd_target);
	uint8_t idx, dir;
	uint8_t *done, *okv;
	float iq0;

	if (!M1_Fric_En) return 0;
	if (a < FRIC_MIN_RPM || a >= FRIC_MIN_RPM + FRIC_N * FRIC_STEP_RPM) return 0;
	/* 旋转中不拖(11-24实测: 10→5直接切会抽, 10→0→5不抽): 相量速率阶跃后转子绕相量
	   打转(相对5rpm×7PP≈6.6电圈/s, ±0.3A力矩反复抽打), 滑窗判定还全判失步→升档重试再抽。
	   换档交给闭环斜坡缓降; 该档留到下次静止起步再学(静止进入负载角从0°柔和建立, 平滑) */
	if (fabsf(M1_Spd_rpm) > 2.0f) return 0;
	idx = (uint8_t)((a - FRIC_MIN_RPM) / FRIC_STEP_RPM);
	dir = (spd_target >= 0.0f) ? 1 : -1;
	done = (dir > 0) ? auto_done_pos : auto_done_neg;
	okv  = (dir > 0) ? fric_pos_ok  : fric_neg_ok;
	if (okv[idx] || done[idx]) return 0;   /* 已学到/本上电已试过 */
	done[idx] = 1;

	iq0 = constrain(1.5f * fabsf(M1_SPD_FF), FI_IQ_MIN, FI_IQ_MAX);
	fi_point(dir, a, FI_SETTLE0_S, &iq0, idx);

	/* 热交接(成败都做: 种子转速≈档速, 偏差交给闭环数拍内收敛; 12-15起观测器
	   重播种——旧直写M1_Spd_rpm下一拍就被测速覆写, 种子形同虚设) */
	M1_SPD_PI.integ = 0.0f;  M1_SPD_PI.primed = 0;
	M1_Spd_IqCmd = 0.0f;
	M1_SpdObs_Seed((float)dir * a);
	return 1;
}

/* 速度环分频: 1=每控制拍执行(12-15测速改α-β观测器后定案): 观测器增益按实测
   dt逐拍现算, 拍率不再牵制测速窗/滞后, 只影响噪声平均深度(越快越干净);
   PI的Ts走SysTick实测dt自适应不受影响。历史存档: !!2026-11-24 MODE2 ts_us列
   实测定案: 主循环~338µs/拍=2.96kHz, 不是15kHz!!(TIM2确为15kHz, pwm.c
   72M/(2*2400); 但循环体338µs跑不完67µs周期, TIM2_Flag布尔合并每~5拍执行1次;
   MODE5注释337µs互证)。11-17"改15"的前提(主环15kHz)不成立: div15实际=197Hz
   速度环——反馈滞后~50ms→Kp高了在过期转速上刹车泵出2-3Hz摆锤(Uq/Vd双顶-8,
   11-24 CSV), Kp低了无人接(0.0001锤死), 5rpm无可用水Kp。11-11摩擦包/kick
   曾在div3下整定。 */
#define SPD_DIV  1

/* ---- 测速: α-β跟踪观测器(2026-12-15, 代换"count滑窗差分+一阶LPF") ----
   旧法三宗罪(5~10rpm匀速瓶颈): ①量化——~2.7ms差分窗内count差只有2~3个,
   1count抖动=±2~5rpm台阶噪声; ②滞后——窗+LPF(旧M1_SPD_TF=8ms)串级总滞后
   >10ms, Kp稍高就在过期转速上刹车泵出2-3Hz摆锤(11-24 CSV实录), Kp天花板
   被反馈路径封死; ③fric判稳门(|err|<2rpm)被量化噪声反复击穿, 1s判稳凑不满。
   新法: 位置二阶跟踪环(匀速观测器)——
     预测 θ += ω·dt;  残差 r = wrap(θ测 − θ预);  校正 θ += α·r, ω += (β/dt)·r
   连续域等效 s²+2ζωn·s+ωn²: 匀速输入速度估计稳态零滞后(平滑不靠滞后换),
   量化噪声被环路积分摊薄(~2.96kHz拍/20Hz带宽下σ≈0.1rpm级, 旧法±2~5rpm),
   加速暂态按ωn收敛(~30ms); α=2ζωn·dt−β, β=(ωn·dt)², 逐拍按实测dt现算,
   节拍抖动自适应。
   失连护栏(代换旧30000rpm/s瞬态限幅): dt越窗(阻塞服务/串口长占; 此窗内
   α≤0.5, 离散稳定裕度成立)或|r|>64count(该拍物理不可能——>64count/拍
   ≈4400rpm; 兼捕SysTick 1.86s回绕混过dt门的长间隙)→只重同步位置、保留
   速度估计(间隙期间真实转速不会跳变)。 */
#define SPD_OBS_BW_HZ   20.0f           /* 观测器带宽Hz: 抬=更快瞬态+更多噪声(σ∝BW^1.5) */
#define SPD_OBS_ZETA    0.8f            /* 阻尼比(0.8=工程惯用, 无超调) */
#define SPD_OBS_R_MAX   64.0f           /* 残差重同步门count */
#define SPD_OBS_DT_MAX  2.5e-3f         /* dt断拍判据s */
#define SPD_OBS_WN      (2.0f * PI * SPD_OBS_BW_HZ)   /* ωn rad/s */

/* 观测器状态(count域): θ折回[0,4096)防float尾数退化(2^24≈4096×4096count) */
static float    obs_theta = 0.0f;       /* 位置估计count */
static float    obs_w = 0.0f;           /* 角速度估计count/s(带符号) */
static uint32_t obs_ts = 0;             /* 上拍SysTick时戳 */
static uint8_t  obs_primed = 0;         /* 位置基准已建立 */

/* 观测器重播种(开环拖动→闭环热交接用): 位置取当前实测, 速度取种子——
   闭环首拍即见真转速, 免PI对着0估吃全误差阶跃 */
static void M1_SpdObs_Seed(float rpm_seed)
{
	obs_theta = (float)M1_count;
	obs_w = rpm_seed * (4096.0f / 60.0f);
	obs_ts = SysTick->VAL;
	obs_primed = 1;
	M1_Spd_rpm = rpm_seed;
}

/* 速度环执行一步: 目标rpm→Iq命令; 测速=α-β观测器, 输出×M1_DIR折算方向 */
float M1_SpdLoop(float spd_ref_rpm)
{
	static uint8_t div_cnt = 0;

	if (++div_cnt < SPD_DIV) return M1_Spd_IqCmd + s_kick;
	div_cnt = 0;

	/* ---- 测速: α-β跟踪观测器(设计/护栏见上方宏注释); PI按节拍更新 ---- */
	if (!obs_primed)
	{
		obs_theta = (float)M1_count;   /* 首拍只建位置基准, ω从0按ωn收敛(~30ms) */
		obs_w = 0.0f;
		obs_ts = SysTick->VAL;
		obs_primed = 1;
		return M1_Spd_IqCmd + s_kick;
	}
	{
		uint32_t ts_now = SysTick->VAL;
		float dt = (float)((obs_ts - ts_now) & 0xFFFFFF) / 9.0f * 1e-6f;
		obs_ts = ts_now;
		if (dt > 1e-5f && dt < SPD_OBS_DT_MAX)
		{
			float th_pred = obs_theta + obs_w * dt;         /* 预测 */
			float r = (float)M1_count - th_pred;
			if (r > 2048.0f)       r -= 4096.0f;            /* 0/4095回绕折算 */
			else if (r < -2048.0f) r += 4096.0f;

			if (r > SPD_OBS_R_MAX || r < -SPD_OBS_R_MAX)
				obs_theta = (float)M1_count;   /* 失连: 只重同步位置, 速度保留 */
			else
			{
				float wdt   = SPD_OBS_WN * dt;
				float beta  = wdt * wdt;
				float alpha = 2.0f * SPD_OBS_ZETA * wdt - beta;
				obs_theta = th_pred + alpha * r;
				obs_w    += (beta / dt) * r;
				if (obs_theta < 0.0f)          obs_theta += 4096.0f;   /* 折回一圈内防尾数退化 */
				else if (obs_theta >= 4096.0f) obs_theta -= 4096.0f;
			}
			M1_Spd_rpm = obs_w * (60.0f / 4096.0f);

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
			/* 角度纹波前馈("匀"二版): bin差分学习(Δerr/驻留=加速度=力矩同相, 一版
			   直学err的−90°积分器相位教训见定义处)+圈缝自愈+查表; 注入与ff同链,
			   共用±1.5A钳与下方5A/s斜坡 */
			float ff_ang = M1_AngFF_Step(spd_ref_rpm, spd_ref_rpm - M1_Spd_rpm, dt);
			float iq_raw = (float)M1_DIR
			             * constrain(PI_Update(&M1_SPD_PI, spd_ref_rpm - M1_Spd_rpm) + ff + ff_ang,
			                         -IQ_LIMIT_BENCH, IQ_LIMIT_BENCH);

			/* Iq命令斜坡5A/s(只防大冲击, 不干扰环路动态; 11-16试过2A/s=大Kp下
			   环路翻摆穿越0.19A破摩区要0.1~0.3s, 命令挪动期电机干停=一停一停, 已回5) */
			float iq_step = 5.0f * dt;
			M1_Spd_IqCmd += constrain(iq_raw - M1_Spd_IqCmd, -iq_step, iq_step);

			/* 起动助攻节拍推进("避"): 更新s_kick, 下方return叠加(绕过斜坡) */
			M1_StickKick(spd_ref_rpm);
		}
	}
	return M1_Spd_IqCmd + s_kick;
}

/* 速度环增益设定(现场整定) */
void SpeedLoop_Init(void)
{
	M1_SPD_PI.Kp = M1_SPD_KP;
	M1_SPD_PI.Ki = M1_SPD_KI;
	M1_SPD_PI.out_max = IQ_LIMIT_BENCH;   /* 输出=Iq命令, 压在台架电流限幅内 */
	M1_SPD_PI.i_err_lim = 25.0f;          /* 积分误差钳位±25rpm: 窜动过冲(err到-100)不进积分,
	                                         防积分被灌空→命令翻正成刹车→复冻→kick反复踹;
	                                         11-27白天试过条件积分冻结(i_err_lim改3)已回退——
	                                         冻结在超速侧不退绕会把平衡点锁死在目标上方(台架
	                                         5rpm实测锁在16rpm), 见PI_Update注释 */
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
				if (faulty) Serial_SendFrame("DRV FAULT\n");
				else        Serial_SendFrame("DRV OK\n");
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
   同侧逼近死区滞后~13°残留(力矩cos13°=97%, 方向不受影响)。
   uq_align=对齐电压V(2026-11-28参数化): 开机校准与gt整定现均5V(≈0.9A)——
   四修gt曾试8V强拖, 台架实测母线22V而voltage_power_supply填15.4(失配×1.43),
   8V命令实际≈11.4V→电流≈2A超采样量程→转子失步ests全乱(-85/-6/-126),
   五修回退5V; 带不动的真根因=物理母线偏低(用户发现并已修), 非校准电压不足 */
float Check_Sensor_Uq(float uq_align)
{
	static const float a_pts[3] = { 0.0f, 2.0f * PI / 3.0f, 4.0f * PI / 3.0f };
	float est[3], d01, d12, d20, spread;
	int i, len;
	static char zline[64];   /* static: 发送跨函数返回, 栈buffer会被后续调用覆写成乱码 */
#define CS_HOLD()  do { uint16_t t; for (t = 0; t < 1200; t += 5) { (void)M1_electricAngle(); delay_ms(5); } } while (0)

	M1_zero_elc_Angle = 0;    /* 标定期零偏清零: e读数=mech×PP×DIR原始值 */
	for (i = 0; i < 3; i++)
	{
		/* 12-14诊断: 每点打印原始count(纯编码器, 不经PP/DIR电角映射)+300ms复采样。
		   判读: cnt步进应±195(=4096/3/7, 120°电角@PP7)±死区; est前后差大=读数在
		   振荡/游走(编码器受扰), cnt乱=转子黏滑卡滞。缘起: DIR翻正后ests仍
		   -150/144/-99, 反推r=(60/6/129)与历史(117/1/236)pt1吻合pt0/2偏-57/-107°,
		   且该几何对刚性转子+定值矢量物理不可能, 3采样点分不清转子卡滞还是读数受扰 */
		char pline[96];        /* 局部即可: Serial_SendFrameBuf同步发完(同main.c MODE5用法) */
		uint16_t c1, c2;
		float e2;
		SetPhaseVoltage(0, uq_align, a_pts[i]);
		CS_HOLD();
		(void)M1_electricAngle();
		c1 = M1_count;
		est[i] = M1_electricAngle() * (180.0f / PI) - (a_pts[i] * (180.0f / PI) + 90.0f);
		while (est[i] > 180.0f)  est[i] -= 360.0f;
		while (est[i] <= -180.0f) est[i] += 360.0f;
		delay_ms(300);
		e2 = M1_electricAngle() * (180.0f / PI) - (a_pts[i] * (180.0f / PI) + 90.0f);
		while (e2 > 180.0f)  e2 -= 360.0f;
		while (e2 <= -180.0f) e2 += 360.0f;
		c2 = M1_count;
		len = sprintf(pline, "# zero pt%d: cnt=%u->%u est=%.0f->%.0f\n",
		              i, c1, c2, (double)est[i], (double)e2);
		Serial_SendFrameBuf((uint8_t *)pline, (uint16_t)len);
	}

	M1_zero_elc_Angle = normalizeAngle((est[0] + est[1] + est[2]) / 3.0f * (PI / 180.0f));

	SetPhaseVoltage(0, 0, 0);
	delay_ms(200);

	/* 三点互差(环形, 每对取min(|d|,360-|d|)的最大值): 跟步正常三值几乎相等(<10°);
	   互差≈120°=转子没跟上命令(拖不动/失步)指纹(11-28: -85/-6/-126; 12-12: 31/150/-92
	   →zero废值→Kp第5档正反馈飞转, "照跑靠Kp全STALL拦截"假设被证伪)。返回给调用方设门 */
	d01 = fabsf(est[0] - est[1]); if (d01 > 180.0f) d01 = 360.0f - d01;
	d12 = fabsf(est[1] - est[2]); if (d12 > 180.0f) d12 = 360.0f - d12;
	d20 = fabsf(est[2] - est[0]); if (d20 > 180.0f) d20 = 360.0f - d20;
	spread = (d01 > d12) ? d01 : d12;
	if (d20 > spread) spread = d20;

	len = sprintf(zline, "# zero v3: ests=%.0f/%.0f/%.0f zero=%.1f deg @%.0fV (spread %.0fdeg)\n",
	              (double)est[0], (double)est[1], (double)est[2],
	              (double)(M1_zero_elc_Angle * 180.0f / PI), (double)uq_align,
	              (double)spread);
	Serial_SendFrameBuf((uint8_t *)zline, (uint16_t)len);
	return spread;
}

/* 默认5V对齐(开机校准路径, 行为同11-16~11-27); gt重装整定走Check_Sensor_Uq(8V)强拖 */
void Check_Sensor(void)
{
	Check_Sensor_Uq(5.0f);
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
	/* 固定零位开关(main.c M1_ZERO_CONST, 2026-11-17): >0=跳开机校准直接用死值
	   (上电不震+零位不再随校准质量波动); 0=跑v3三点校准(上电打"# zero v3"行可抄数) */
	{
		extern float M1_ZERO_CONST;
		if (M1_ZERO_CONST > 0.0f)
			M1_zero_elc_Angle = M1_ZERO_CONST * PI / 180.0f;
		else if (!M1_Skip_Cal)
			Check_Sensor();
	}
}
