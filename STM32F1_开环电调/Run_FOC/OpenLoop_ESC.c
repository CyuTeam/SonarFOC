/**
 * @file    OpenLoop_ESC.c
 * @brief   开环V/F电调控制实现 —— 六步换相版(2026-11-23按FOC驱动V2.0板改)
 *          替换CangyuShip两路外购电调; 由SVPWM正弦三相同导改为六步梯形波:
 *          每个60°电角度扇区内只有两相导通(源相上桥PWM斩波+沉相下桥常通),
 *          第三相上/下桥输出全低电平(浮空) —— 防大电流下第三相经桥臂
 *          分流导致发热。
 *
 *          控制律: 目标电频率f_tgt=油门×OL_F_Max → 斜坡逼近f(限DF_MAX)
 *          → 电压U=U_MIN+(U_MAX-U_MIN)·|f|/OL_F_Max → 角度θ+=2π·f·Ts
 *          → 扇区k=⌊θ/60°⌋查表得 源相/沉相/浮空相 → 输出六路桥臂电平
 *          起动: 上电立即ALIGN(扇区0: A+PWM/B−/C浮, 矢量30°拖转子)后回IDLE,
 *          给油直接进RUN: 起步角=对齐位超前90°电角度(正转120°/反转300°,
 *          定子磁场超前转子d轴90°即q轴, 最大起动转矩), 再从F_START爬升
 *
 *          换相防直通(死区): 本板下桥PB13/14/15无TIM1_CHxN, 同桥臂硬件
 *          互补不可实现; 六步制同桥臂H/L不同时开关, 换相用"先断后通":
 *          换相拍全断(上桥CCR=0在PWM更新事件生效, 下桥GPIO立即拉低),
 *          下一拍才开通新扇区, 同桥臂关断→开通间隔≥1个PWM周期(66.7µs)
 *          +2µs栅极放电保护; TIM1 BDTR另有1µs硬件死区(为改板CHxN预留)
 *
 *          串口命令(Serial.c解析): 'V±油门\n'(-1~+1) / 'B电压V\n'(恒压覆盖,
 *          诊断通道走专用顶OL_U_B_MAX不受U_LIMIT钳, B0回压频曲线) / 'F频率Hz\n'
 *          (1~400改满油门电频率上限, F0回编译默认) / 'D爬升率Hz/s\n'(1~100改
 *          电频率爬升率, D0回编译默认; 12-08失步排查: DF 5vs20是仅存代码差异)
 *          / 'A超前角°\n'(0~40改换相超前角, A0关, 满速生效随频率线性;
 *          12-08: B10@0.7仍失步判相位滞后, 超前换相补偿电流滞后角)
 *
 *          油门来源仲裁(2026-12-18上船接入, 用户定案"满油门=曲线顶8V"+双向映射):
 *          PA0船体主控PWM油门(50Hz/1000~2000us, 1500us=停, pwm_in.c捕获)优先,
 *          线性映射1000us=满倒车thr=-1 / 2000us=满前进thr=+1, 与Thruster_Task
 *          倒车/DP差速全兼容; 断链(曾收到帧后500ms无新帧)失控保护归零滑停,
 *          链路恢复自动回PWM; 上电后从未收到帧(台架不接线)→串口'V'全权。
 *          满油门稳态=200Hz@8V(压频曲线顶), 等效台架"V5B8"稳态工作点而
 *          起步仍走3V低压安全爬升(12-18用户定案: B8式全程恒压起步0.5Hz@8V
 *          ≈2.7倍起动转矩必失步, 否决; 曲线顶只改OL_U_MAX 9→8)
 */

#include "stm32f10x.h"
#include "DFOC.h"
#include "Serial.h"
#include "pwm_in.h"
#include "OpenLoop_ESC.h"
#include <math.h>

/* ================= 开环V/F参数区(换电机/推进器只改这里) ================= */
#define OL_VBUS          24.0f   /* 母线电压V(占空比=U/Vbus换算基准);
                                   2026-11-14台架电源24V(原16.7=4S设定, 实际24V下
                                   输出电压虚高44%); 上船按电池实际电压改回 */
#define OL_PP            7       /* 极对数: 仅遥测换算rpm, 不参与控制 */
#define OL_F_MAX_ELEC    200.0f  /* 满油门电频率Hz默认值(可'F'命令运行时改, 冲最高转).
                                   2026-11-14恒压3V已验证9.9Hz同步; 2026-11-20为冲
                                   高转速默认放到200Hz≈1714rpm, 同步边界待台架扫定 */
#define OL_F_MAX_LIMIT   400.0f  /* 'F'命令接受的电频率上限Hz(防误输) */
#define OL_F_START_ELEC  0.5f    /* 起动电频率Hz(过低抖动, 过高失步) */
#define OL_DF_MAX        5.0f    /* 电频率爬升率Hz/s(升/降频同限); 11-27台架20Hz/s
                                   在0.6档即失步, 降5后0.6/0.7过(该改动一直未入库,
                                   12-05水中0.7失步后补回); 水负载更重, 边界待扫定 */
#define OL_DF_MAX_LIMIT  100.0f  /* 'D'命令接受的爬升率上限Hz/s(防误输) */
#define OL_U_ALIGN       5.0f    /* 转子对齐电压V(扇区0恒定驱动) */
#define OL_T_ALIGN_MS    3000    /* 对齐保持ms(转子+螺旋桨惯量越大越长) */
#define OL_U_MIN         3.0f    /* 电压曲线起始V(低速端, 已验证) */
#define OL_U_MAX         8.0f    /* 压频曲线满频电压V。2026-12-18上船PWM油门接入
                                   定案9→8: 满油门稳态=200Hz@8V, 等效台架"V5B8"
                                   工作点(V5钳1=满油门, B8=8V)——但B8式全程恒压
                                   起0.5Hz@8V≈2.7倍起动转矩必失步(12-08教训同源)
                                   而否决, 取曲线顶方案: 起步仍U_MIN=3V温和爬升,
                                   频率到顶电压才到8V。沿革: 12-08晚判U_MAX=12版
                                   曲线0.6档8.4V提速即失步, 而同日9V版0.6档6.6V
                                   可稳到顶——同频120Hz电压更高反而更早失步 →
                                   过励磁失稳(hunting嫌疑)非转矩不足, 天花板模型
                                   对该失步失效, 回退9; 低速端U_MIN=3V温和起动
                                   不变, B起步前必B0(12V@0.5Hz≈4倍起动转矩必失步) */
#define OL_U_LIMIT       12.0f    /* 输出电压硬顶V: 只钳压频曲线('B'诊断覆盖走
                                   专用顶OL_U_B_MAX); 无限流环, 失步电流∝U需盯
                                   母流。11-27曾5→7→9; 12-08岸上9V与5V同样几十
                                   秒失步且电机不烫→热假说否决, 回退定案5V;
                                   "160Hz稳态天花板"原判存疑, 待'B'阶梯复验 */
#define OL_U_B_MAX       9.0f   /* 'B'恒压覆盖专用电压顶V: 诊断通道不受U_LIMIT
                                   钳(12-08踩坑: U_LIMIT=5时B6被静默钳成B5,
                                   "B6没用"实为电压根本没加上, 阶梯测试空炮);
                                   堵转电流≈U/(2R)≈1.1A@12V, B7以上全程盯母流 */
#define OL_THR_START     0.10f   /* 起动油门门限(低于此视为停) */
#define OL_STOP_HZ       0.2f    /* RUN态降频到此值以下且油门为零→回IDLE */
#define OL_PWM_TOUT_MS   500     /* PWM断链失控保护ms: 曾收到有效帧后此时长内无新帧
                                   →油门归零滑停(50Hz下连丢25帧才算断, 船体待机/
                                   急停/丢控发的是1500us停止帧并非断帧, 不误触发;
                                   与Thruster_Task丢控停车500ms同宽); PA0下拉,
                                   线断/对端死机=无沿=必断链可检出 */
#define OL_THR_LIMIT     1.00f   /* 调试油门限幅(串口命令封顶);
                                   参数定稿后建议改回0.5~1.0按船况 */
#define OL_DUTY_MAX      0.95f   /* 源相占空比上限: 保留5%下管时间给FD6288
                                   自举电容充电, 防100%直通自举失效 */
#define OL_ADV_DEG      0.0f    /* 满速换相超前角°电角度(编译默认0=关, 'A'命令扫)。
                                   12-08 B10(真10V)@0.7仍失步→判电压幅值已非瓶颈,
                                   剩余嫌疑=相电流相位滞后: 电流建立τ=L/R≈375µs,
                                   滞后角atan(ωL/R)@140Hz≈18°, 叠加六步60°窗内
                                   换相电流从头建立的固有滞后→有效转矩角偏离最优;
                                   超前换相(hobby电调"进角")把换相点前移补偿之。
                                   随频率线性生效: 低速≈0不动起步, 满速=设定值 */
#define OL_ADV_LIMIT     40.0f  /* 'A'命令接受的超前角上限°(防误输) */
/* 派生常量 */
#define OL_TS            (1.0f / 15000.0f)                  /* 控制周期s(15kHz) */
#define _2PI             6.28318530718f
#define OL_THETA_ALIGN   (1.0f / 6.0f * _2PI)  /* 对齐矢量=扇区0中心30°电角度 */
#define OL_THETA_START_FWD (_2PI / 3.0f)       /* 正转起步角120°=对齐位30°+90°超前
                                   (q轴最大起动转矩) */
#define OL_THETA_START_REV (5.0f / 6.0f * _2PI) /* 反转起步角300°=对齐位30°-90° */

extern float M1_Uq_Cmd;       /* 定义在Serial.c('B'命令), 开环用作台架电压覆盖V */
extern float M1_Fmax_Cmd;     /* 定义在Serial.c('F'命令): >0=运行时满油门电频率Hz */
extern float M1_Df_Cmd;       /* 定义在Serial.c('D'命令): >0=运行时爬升率Hz/s */
extern float M1_Adv_Cmd;      /* 定义在Serial.c('A'命令): 换相超前角°(0=关) */

/* 遥测量 */
float   OL_Throttle = 0.0f;
float   OL_FreqElec = 0.0f;
float   OL_F_Max = OL_F_MAX_ELEC;   /* 当前满油门电频率Hz('F'命令可改) */
float   OL_DF = OL_DF_MAX;          /* 当前电频率爬升率Hz/s('D'命令可改) */
float   OL_AdvDeg = OL_ADV_DEG;     /* 当前满速超前角°('A'命令可改) */
float   OL_Uout = 0.0f;
float   OL_Rpm = 0.0f;
uint8_t OL_State = OL_STATE_IDLE;

/* ============ 六步换相扇区表: k=⌊θ/(60°)⌋, θ∈[0,2π) ============ */
/* 源相(上桥PWM斩波) / 沉相(下桥常通); 浮空相=余下相, 其2路输出全低:
   防大电流下第三相导通分流发热)。正转序列(θ增): A+B−, A+C−, B+C−, B+A−,
   C+A−, C+B−; 反转θ减自动逆向遍历同表 */
static const uint8_t SEC_SRC[6]  = {0, 0, 1, 1, 2, 2};   /* 源相: 0=A 1=B 2=C */
static const uint8_t SEC_SINK[6] = {1, 2, 2, 0, 0, 1};   /* 沉相 */

/* 换相状态: 当前已开通扇区/换相死区中的待开通扇区; -1=全关 */
static int8_t sec_cur  = -1;
static int8_t sec_pend = -1;

/* 相索引→桥臂输出 */
static void PH_High(uint8_t ph, uint16_t ccr)
{
	switch (ph)
	{
	case 0:  M1_PWM_A(ccr); break;
	case 1:  M1_PWM_B(ccr); break;
	default: M1_PWM_C(ccr); break;
	}
}

static void PH_Low(uint8_t ph, uint8_t on)
{
	switch (ph)
	{
	case 0:  M1_LOW_A(on); break;
	case 1:  M1_LOW_B(on); break;
	default: M1_LOW_C(on); break;
	}
}

/* 全桥关断: 上桥CCR=0(更新事件生效)+下桥全低; 用于IDLE/换相断路拍 */
static void OL_AllOff(void)
{
	M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);
	M1_LOW_A(0); M1_LOW_B(0); M1_LOW_C(0);
	sec_cur  = -1;
	sec_pend = -1;
}

/* 六步扇区输出(每拍调用): k=目标扇区0~5, duty=源相占空比CCR
   换相时序(先断后通, 防同桥臂直通):
     拍N  (k变): 全断 —— 源相CCR=0在本拍PWM更新事件起关断上桥,
                 下桥GPIO立即全低;
     拍N+1      : 开通新扇区 —— 上桥在H确实关断≥1个更新周期后才给
                 下桥通电, 间隔≥66.7µs, 再加2µs栅极放电保护nop环 */
static void OL_SectorDrive(int8_t k, uint16_t duty)
{
	volatile uint16_t guard;

	if (sec_pend >= 0)
	{
		/* 换向死区期满, 开通新扇区(先沉相下桥, 后源相上桥) */
		for (guard = 0; guard < 144u; guard++) ;   /* ≥2µs栅极放电保护 */
		PH_Low(SEC_SINK[sec_pend], 1);
		PH_High(SEC_SRC[sec_pend], duty);
		sec_cur  = sec_pend;
		sec_pend = -1;
	}
	else if (k != sec_cur)
	{
		/* 换相断路拍: 全断, 新扇区下一拍才开通 */
		OL_AllOff();
		sec_pend = k;
	}
	else if (sec_cur >= 0)
	{
		/* 扇区内: 只更新源相占空比(CCR预装载, 无毛刺) */
		PH_High(SEC_SRC[sec_cur], duty);
	}
}

/* 系统初始化(替代FOC_Init): 开环无编码器/无电流采样, 只备六路桥臂输出 */
void OpenLoop_Init(void)
{
	voltage_power_supply = OL_VBUS;
	PWM_Init();                   /* TIM1上桥三路15kHz + 下桥GPIO + TIM2节拍 */
}

/* 执行一步(15kHz): 串口油门 → 状态机 → 遥测 */
void OpenLoop_Tick(void)
{
	static uint8_t  state = OL_STATE_ALIGN;   /* 上电立即进对齐(不等油门) */
	static uint32_t align_cnt = 0;
	static float    f_elec = 0.0f;        /* 当前电频率Hz(带符号) */
	static float    angle = 0.0f;         /* 开环电角度rad */
	float thr;
	float u_out = 0.0f;
	uint16_t duty = 0;                /* 源相占空比CCR */

	/* ---- 1. 油门源仲裁(2026-12-18上船接入): PWM(链路活时优先)/串口/断链归零 ---- */
	{
		static uint8_t  pwmin_seen = 0;   /* 上电后曾收到有效PWM帧(台架不接线恒0) */
		static uint32_t pwmin_last = 0;   /* 最近有效帧时刻(15kHz拍计数) */
		static uint32_t tick_cnt   = 0;   /* 15kHz拍计数(uint32回绕8天, 减法天然安全) */

		tick_cnt++;
		if (PWMIN_NewFrame)               /* pwm_in.c EXTI置位, 50Hz=每20ms一帧 */
		{
			PWMIN_NewFrame = 0;
			pwmin_seen = 1;
			pwmin_last = tick_cnt;
		}

		if (!pwmin_seen)
			thr = constrain(M1_Spd_Cmd, -OL_THR_LIMIT, OL_THR_LIMIT);
			               /* 台架: PWM线未接从未见帧, 串口'V'全权(发一次保持,
			                  V0停; 上船后船体上电即发帧, 串口V不再干预) */
		else if ((uint32_t)(tick_cnt - pwmin_last) <= (uint32_t)OL_PWM_TOUT_MS * 15u)
			thr = constrain(((float)PWMIN_PulseUs - 1500.0f) / 500.0f,
			                -OL_THR_LIMIT, OL_THR_LIMIT);
			               /* 上船: 1000us=满倒车thr=-1 ~ 1500us=停 ~ 2000us=满前
			                  进+1 线性双向(与Thruster_Task电调约定一致, 倒车/
			                  DP差速全兼容); |thr|<OL_THR_START(±50us)视为停 */
		else
			thr = 0.0f;           /* 断链失控保护: 归零降频滑停, 链路恢复自动回PWM */
	}
	OL_Throttle = thr;

	/* ---- 2. 满油门电频率上限: 'F'命令运行时改(F0/未发=编译默认) ---- */
	if (M1_Fmax_Cmd >= 1.0f && M1_Fmax_Cmd <= OL_F_MAX_LIMIT)
		OL_F_Max = M1_Fmax_Cmd;
	else
		OL_F_Max = OL_F_MAX_ELEC;

	/* ---- 2b. 电频率爬升率: 'D'命令运行时改(D0/未发=编译默认) ---- */
	if (M1_Df_Cmd >= 1.0f && M1_Df_Cmd <= OL_DF_MAX_LIMIT)
		OL_DF = M1_Df_Cmd;
	else
		OL_DF = OL_DF_MAX;

	/* ---- 2c. 换相超前角: 'A'命令运行时改(A0/未发=编译默认0=关) ---- */
	if (M1_Adv_Cmd >= 0.0f && M1_Adv_Cmd <= OL_ADV_LIMIT)
		OL_AdvDeg = M1_Adv_Cmd;
	else
		OL_AdvDeg = OL_ADV_DEG;

	/* ---- 3. 状态机 ---- */
	switch (state)
	{
	case OL_STATE_IDLE:
		OL_AllOff();               /* 全桥关断: 零电流零磁场, 不发热 */
		f_elec = 0.0f;
		angle = 0.0f;
		/* 上电已对齐过(转子在扇区0中心30°), 给油直接起步, 不再重新对齐;
		   注意: 停转释放后转子可能漂移, 90°超前仅上电后首次起步严格成立 */
		if (fabsf(thr) >= OL_THR_START)
		{
			state = OL_STATE_RUN;
			f_elec = (thr >= 0.0f ? 1.0f : -1.0f) * OL_F_START_ELEC;
			angle  = (thr >= 0.0f) ? OL_THETA_START_FWD : OL_THETA_START_REV;
			                    /* 起步矢量=对齐位±90°电角度, 超前转子d轴 */
		}
		break;

	case OL_STATE_ALIGN:
		align_cnt++;
		/* 扇区0(A+PWM/B−/C浮)固定驱动: 矢量30°拖转子到电角度30° */
		duty = (uint16_t)(OL_U_ALIGN / voltage_power_supply * PWM_ARR);
		OL_SectorDrive(0, duty);
		u_out = OL_U_ALIGN;
		if (align_cnt >= (uint32_t)OL_T_ALIGN_MS * 15u)   /* 保持期满释放回IDLE */
		{
			OL_AllOff();
			state = OL_STATE_IDLE;
			align_cnt = 0;
		}
		break;

	case OL_STATE_RUN:
	{
		/* 目标电频率=油门×上限, 斜坡逼近(油门归零自然降频停转) */
		float f_tgt = thr * OL_F_Max;
		f_elec += constrain(f_tgt - f_elec, -OL_DF * OL_TS, OL_DF * OL_TS);

		/* 角度积分(每拍归一化, 防float大数精度流失);
		   θ减=反向旋转, 同一扇区表自动逆向遍历 */
		angle += _2PI * f_elec * OL_TS;
		if (angle >= _2PI)      angle -= _2PI;
		else if (angle < 0.0f)  angle += _2PI;

		/* 压频斜线: 低频U_MIN → 满频U_MAX */
		u_out = OL_U_MIN + (OL_U_MAX - OL_U_MIN) * fabsf(f_elec) / OL_F_Max;
		if (u_out > OL_U_MAX) u_out = OL_U_MAX;

		/* 电压硬顶: 只钳压频曲线('B'诊断覆盖除外, 见下) */
		if (u_out > OL_U_LIMIT) u_out = OL_U_LIMIT;

		/* 台架电压覆盖: 串口'B'+电压V直接指定恒压(B0=回压频曲线)。
		   12-08踩坑修正: 原"B覆盖也受U_LIMIT钳"使U_LIMIT=5时B6被静默
		   钳成B5, "B6没用"实为电压根本没加上(阶梯测试空炮)——B是诊断
		   通道, 改走专用顶OL_U_B_MAX不受U_LIMIT钳; 无限流环, 失步时
		   电流≈U/(2R相), B7以上每档≤10s全程盯母流 */
		if (M1_Uq_Cmd > 0.0f) u_out = constrain(M1_Uq_Cmd, 0.0f, OL_U_B_MAX);

		/* 占空比=U/Vbus(六步: D×Vbus直接加在导通两相绕组串联上),
		   上限95%保FD6288自举刷新 */
		duty = (uint16_t)(constrain(u_out / voltage_power_supply,
		                            0.0f, OL_DUTY_MAX) * PWM_ARR);

		/* 扇区号θ/60°→查表输出(换相由OL_SectorDrive先断后通)。
		   换相超前: 换相点沿运动方向前移adv(随频率线性, 满速=OL_AdvDeg),
		   正转θ增取+、反转θ减取−(反转θ在减, 前移=更小角度);
		   起步f≈0时adv≈0, 不影响起动矢量 */
		{
			float adv = OL_AdvDeg * (fabsf(f_elec) / OL_F_Max) * (_2PI / 360.0f);
			float ang_eff = angle + (f_elec >= 0.0f ? adv : -adv);
			if (ang_eff >= _2PI)      ang_eff -= _2PI;   /* 归一化护栏 */
			else if (ang_eff < 0.0f)  ang_eff += _2PI; 
			int8_t k = (int8_t)(ang_eff * (6.0f / _2PI));
			if (k > 5)  k = 5;      /* float边界护栏 */
			if (k < 0)  k = 0;
			OL_SectorDrive(k, duty);
		}

		/* 油门回零且已降频到近停 → 回IDLE(全桥关断, 免持续磁场发热) */
		if (thr == 0.0f && fabsf(f_elec) < OL_STOP_HZ)
		{
			OL_AllOff();
			state = OL_STATE_IDLE;
		}
		break;
	}

	default:                              /* 防御分支: 无故障源, 不可达 */
		OL_AllOff();
		f_elec = 0.0f;
		angle = 0.0f;
		state = OL_STATE_IDLE;
		break;
	}

	OL_FreqElec = f_elec;
	OL_State = state;

	/* ---- 4. 遥测(列含义见Protocol.c注) ---- */
	OL_Uout = u_out;
	OL_Rpm = f_elec * 60.0f / (float)OL_PP;   /* 电频率→机械rpm(给定值非实测) */
	M1_Uq = u_out;
}
