/**
 * @file    gainstore.c
 * @brief   速度环增益(Kp/Ki/FF)+电零位Flash存储实现(2026-11-27), 设计要点见gainstore.h
 *          含'gt'自动整定服务: 用户手调规程程序化(Kp=Ki=0起步→Kp扫5圈不停→Ki连续活调
 *          →阶段3阶跃体检精调: 10→15→10rpm阶跃测超调/稳态误差, 保守修调Ki+Kp边际试探)
 *
 * 擦写时机铁律(为什么GainStore_Write只在服务里调): 同mechzero——页擦除典型
 * 20~40ms取指总线停摆, PWM冻结在最后CCR。所以服务先短路制动(CCR=0, 冻结在
 * 零矢量=下管全开, 电机无激励)再碰Flash, 绝不在带载运行/中断里擦写。
 *
 * 断电安全: 写入只在PWM已归零后发生; 擦/写中途掉电最坏=记录残缺→下次CRC不过
 * →回退代码默认(与"从未入库"同路径), 不会带伤运行。
 */

#include "gainstore.h"
#include "stm32f10x_flash.h"
#include "pwm.h"        /* M1_PWM_A/B/C: 制动归零 */
#include "DFOC.h"       /* PI结构体/控制环函数/M1_Spd_rpm等全量 */
#include "TIM.h"        /* TIM2_Flag: gt试跑循环节拍(同fi拖动消费方式) */
#include "Delay.h"      /* delay_ms(小写!纯软件空转, 不动SysTick计数模式) */
#include "Serial.h"
#include "Protocol.h"   /* SendDataPacket: 阶段3体检期CSV波形(内部300分频自成12.5Hz, VOFA看阶跃跟随) */
#include <stdio.h>
#include <math.h>

#define PI 3.14159265359f

extern float M1_SPD_FF;                /* 摩擦前馈常数A, 定义在main.c(DFOC.c:49同款extern) */
extern float M1_ZERO_CONST;           /* 电零位常数度, 定义在main.c; FOC_Init内>0=跳三点校准直用 */
extern float M1_zero_elc_Angle;       /* M1零电角度rad(上电校准或CONST换算的活值), 定义在DFOC.c:27 */
extern int M1_DIR;                    /* 编码器方向系数, 定义在main.c:20; 12-14横幅自报真值(烧没烧对一眼可辨) */
extern volatile uint16_t Serial_RX_Lines;  /* 非空行计数(ISR递增): gt运行期差值>0=用户中止(12-14) */

/* 运行时状态: USART1 ISR置, MODE3主循环各服务消费 */
volatile uint8_t M1_Gain_Req = 0;
volatile uint8_t M1_Gain_Tune_Req = 0;

/* 电零位活值->度(入库坐标系, 与M1_ZERO_CONST同语义): 折到[0,360)防脏值过读校验 */
static float gs_zero_deg(void)
{
	float z = M1_zero_elc_Angle * (180.0f / PI);
	while (z < 0.0f)    z += 360.0f;
	while (z >= 360.0f) z -= 360.0f;
	return z;
}

/* CRC16-CCITT(与mechzero同算法各持一份, 两模块保持独立): 多项式0x1021, 初值0xFFFF */
static uint16_t GS_Crc16(const uint8_t *p, uint16_t n)
{
	uint16_t crc = 0xFFFF;
	uint16_t i;
	while (n--)
	{
		crc ^= (uint16_t)(*p++) << 8;
		for (i = 0; i < 8; i++)
			crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
	}
	return crc;
}

/* 浮点<->位模式(小端手工拼装用, 不做对齐假设, 不解引用双关指针) */
static uint32_t gs_f2u(float f)    { union { float f; uint32_t u; } c; c.f = f; return c.u; }
static float    gs_u2f(uint32_t u) { union { float f; uint32_t u; } c; c.u = u; return c.f; }

/* 从倒数第二页原始字节拼出记录(小端手工解包) + 全项校验 */
uint8_t GainStore_Read(struct GS_Rec *out)
{
	const uint8_t *p = (const uint8_t *)GS_PAGE_ADDR;
	uint32_t magic = (uint32_t)p[0] | ((uint32_t)p[1] << 8)
	               | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);

	if (magic != GS_MAGIC) return 0;          /* 擦后全0xFF/从未写入/魔术不符 */

	out->magic    = magic;
	out->ver      = (uint16_t)(p[4] | ((uint16_t)p[5] << 8));
	out->cals     = (uint16_t)(p[6] | ((uint16_t)p[7] << 8));
	out->kp       = gs_u2f((uint32_t)p[8]  | ((uint32_t)p[9]  << 8) | ((uint32_t)p[10] << 16) | ((uint32_t)p[11] << 24));
	out->ki       = gs_u2f((uint32_t)p[12] | ((uint32_t)p[13] << 8) | ((uint32_t)p[14] << 16) | ((uint32_t)p[15] << 24));
	out->ff       = gs_u2f((uint32_t)p[16] | ((uint32_t)p[17] << 8) | ((uint32_t)p[18] << 16) | ((uint32_t)p[19] << 24));
	out->zero_elc = gs_u2f((uint32_t)p[20] | ((uint32_t)p[21] << 8) | ((uint32_t)p[22] << 16) | ((uint32_t)p[23] << 24));
	out->crc      = (uint16_t)(p[24] | ((uint16_t)p[25] << 8));
	out->rsvd     = (uint16_t)(p[26] | ((uint16_t)p[27] << 8));

	if (out->ver != GS_VER)                                return 0; /* 旧版布局: 判废走默认 */
	if (GS_Crc16(p, 24) != out->crc)                       return 0; /* 残缺/位翻转: 判废走默认 */
	if (!(out->kp >= GS_KP_MIN && out->kp <= GS_KP_MAX))    return 0; /* 量程护栏 */
	if (!(out->ki >= GS_KI_MIN && out->ki <= GS_KI_MAX))    return 0;
	if (!(out->ff >= GS_FF_MIN && out->ff <= GS_FF_MAX))    return 0;
	if (!(out->zero_elc >= GS_ZERO_MIN && out->zero_elc <= GS_ZERO_MAX)) return 0;
	return 1;
}

/* 擦页+编程28字节+读回验证。调用前提: PWM已归零矢量。返回1=验证通过 */
uint8_t GainStore_Write(float kp, float ki, float ff, float zero_elc)
{
	struct GS_Rec old;
	uint16_t w[14];                            /* 14个半字=28字节 */
	uint8_t  b[28];
	uint8_t  i;
	uint16_t cals_new, crc;
	uint32_t u;

	/* 入库次数续累计(旧记录CRC不过也照样+1, cals只是寿命观测不是数据) */
	if (!GainStore_Read(&old)) old.cals = 0;
	cals_new = (uint16_t)(old.cals + 1);

	b[0] = (uint8_t)(GS_MAGIC);         b[1] = (uint8_t)(GS_MAGIC >> 8);
	b[2] = (uint8_t)(GS_MAGIC >> 16);   b[3] = (uint8_t)(GS_MAGIC >> 24);
	b[4] = (uint8_t)(GS_VER);           b[5] = 0;
	b[6] = (uint8_t)cals_new;           b[7] = (uint8_t)(cals_new >> 8);
	u = gs_f2u(kp);
	b[8] = (uint8_t)u;  b[9] = (uint8_t)(u >> 8);  b[10] = (uint8_t)(u >> 16); b[11] = (uint8_t)(u >> 24);
	u = gs_f2u(ki);
	b[12] = (uint8_t)u; b[13] = (uint8_t)(u >> 8); b[14] = (uint8_t)(u >> 16); b[15] = (uint8_t)(u >> 24);
	u = gs_f2u(ff);
	b[16] = (uint8_t)u; b[17] = (uint8_t)(u >> 8); b[18] = (uint8_t)(u >> 16); b[19] = (uint8_t)(u >> 24);
	u = gs_f2u(zero_elc);
	b[20] = (uint8_t)u; b[21] = (uint8_t)(u >> 8); b[22] = (uint8_t)(u >> 16); b[23] = (uint8_t)(u >> 24);
	/* b[24..25]=CRC(算完回填), b[26..27]=0xFFFF凑整 */
	b[26] = 0xFF; b[27] = 0xFF;
	{
		crc = GS_Crc16(b, 24);
		b[24] = (uint8_t)crc; b[25] = (uint8_t)(crc >> 8);
	}
	for (i = 0; i < 14; i++)
		w[i] = (uint16_t)(b[2 * i] | ((uint16_t)b[2 * i + 1] << 8));

	/* 标准FPEC序列: 解锁->清标志->页擦除->半字编程->上锁(库函数内部自等BSY) */
	FLASH_Unlock();
	FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
	if (FLASH_ErasePage(GS_PAGE_ADDR) != FLASH_COMPLETE) { FLASH_Lock(); return 0; }
	for (i = 0; i < 14; i++)
	{
		if (FLASH_ProgramHalfWord(GS_PAGE_ADDR + (uint32_t)i * 2, w[i]) != FLASH_COMPLETE)
		{
			FLASH_Lock();
			return 0;
		}
	}
	FLASH_Lock();

	/* 读回验证: 逐半字比对 */
	for (i = 0; i < 14; i++)
	{
		uint16_t rb = *(volatile uint16_t *)(GS_PAGE_ADDR + (uint32_t)i * 2);
		if (rb != w[i]) return 0;
	}
	return 1;
}

/* 上电读取: 只读不擦(ms级, 任意时刻安全)。有效则覆盖main.c代码默认增益+零位--
   必须发生在FOC_Init(内含SpeedLoop_Init拷增益/CONST>0跳校准)之前, 否则不生效 */
void GainStore_Init(void)
{
	struct GS_Rec rec;
	static char line[112];   /* static: TXE中断发送跨函数返回, 栈buffer会被覆写 */
	int len;

	if (GainStore_Read(&rec))
	{
		M1_SPD_KP = rec.kp;
		M1_SPD_KI = rec.ki;
		M1_SPD_FF = rec.ff;
		M1_ZERO_CONST = rec.zero_elc;   /* FOC_Init内>0=跳三点校准直读(上电不震) */
		len = sprintf(line, "# gain: FLASH Kp=%.4f Ki=%.4f FF=%.3f zero=%.1fdeg (cal#%u) -- code defaults masked\n",
		              (double)rec.kp, (double)rec.ki, (double)rec.ff,
		              (double)rec.zero_elc, (unsigned)rec.cals);
	}
	else
	{
		/* 无记录/损坏: 沿用main.c代码默认, 调机后gs/gt入库 */
		len = sprintf(line, "# gain: NO RECORD -> code defaults (tune then send 'gt' or 'gs')\n");
	}
	Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
}

/* gs/gc/gv主循环服务: 消费M1_Gain_Req(MODE3上下文)。
   gv=纯查看零动作; gs/gc先短路制动+喂AS5600滤波(GS_BRAKE_MS, 擦写铁律)再动Flash,
   末尾清PI恢复态(fi收尾同款, MODE3斜坡自动重爬), 整段阻塞~0.4s遥测暂停无害 */
void GainStore_Service(void)
{
	static char line[128];
	struct GS_Rec rec;
	float kp, ki, ff, zero;
	int len;
	uint8_t req = M1_Gain_Req;

	if (!req) return;
	M1_Gain_Req = 0;                 /* 消费(执行中再收命令则下一轮重跑, 行为正确) */

	if (req == 3)                    /* gv: RAM/Flash对照, 不动电机不碰Flash */
	{
		kp = M1_SPD_PI.Kp; ki = M1_SPD_PI.Ki; ff = M1_SPD_FF; zero = gs_zero_deg();
		if (GainStore_Read(&rec))
			len = sprintf(line, "# gain: RAM Kp=%.4f Ki=%.4f FF=%.3f zero=%.1f | FLASH Kp=%.4f Ki=%.4f FF=%.3f zero=%.1f (cal#%u)\n",
			              (double)kp, (double)ki, (double)ff, (double)zero,
			              (double)rec.kp, (double)rec.ki, (double)rec.ff, (double)rec.zero_elc,
			              (unsigned)rec.cals);
		else
			len = sprintf(line, "# gain: RAM Kp=%.4f Ki=%.4f FF=%.3f zero=%.1f | FLASH none\n",
			              (double)kp, (double)ki, (double)ff, (double)zero);
		Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
		return;
	}

	if (M1_DRV_Fault)
	{
		Serial_SendFrame("# gs/gc: ABORT drv-fault\n");
		return;
	}

	/* 短路制动窗口: 顺带持续读角度喂AS5600毛刺滤波(滤波器要连续喂数) */
	SetPhaseVoltage(0, 0.0f, 0.0f);
	M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);
	{
		uint16_t t;
		for (t = 0; t < GS_BRAKE_MS; t += 5) { (void)M1_electricAngle(); delay_ms(5); }
	}

	if (req == 1)                    /* gs: 当前RAM活值入库(PI成员+FF+电零位) */
	{
		kp = M1_SPD_PI.Kp; ki = M1_SPD_PI.Ki; ff = M1_SPD_FF; zero = gs_zero_deg();
		if (!(kp >= GS_KP_MIN && kp <= GS_KP_MAX)      /* Kp=0(未调)或NaN: 拒存 */
		    || !(ki >= GS_KI_MIN && ki <= GS_KI_MAX)
		    || !(ff >= GS_FF_MIN && ff <= GS_FF_MAX))
		{
			len = sprintf(line, "# gs: REJECT implausible Kp=%.4f Ki=%.4f FF=%.3f -- tune first\n",
			              (double)kp, (double)ki, (double)ff);
		}
		else if (GainStore_Write(kp, ki, ff, zero))
		{
			len = sprintf(line, "# gs: saved Kp=%.4f Ki=%.4f FF=%.3f zero=%.1fdeg\n",
			              (double)kp, (double)ki, (double)ff, (double)zero);
		}
		else
		{
			len = sprintf(line, "# gs: FLASH FAIL (values live in RAM only, retry)\n");
		}
	}
	else                             /* gc: 清记录(只擦页不编程), 下次开机回退代码默认 */
	{
		FLASH_Unlock();
		FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
		if (FLASH_ErasePage(GS_PAGE_ADDR) == FLASH_COMPLETE)
			len = sprintf(line, "# gc: cleared (code defaults on next boot, RAM unchanged)\n");
		else
			len = sprintf(line, "# gc: FLASH FAIL (retry)\n");
		FLASH_Lock();
	}

	/* 恢复态(fi收尾同款): 清PI防恢复电压突跳, MODE3斜坡从0自动重爬 */
	M1_ID_PI.integ = 0.0f;  M1_ID_PI.primed = 0;
	M1_IQ_PI.integ = 0.0f;  M1_IQ_PI.primed = 0;
	M1_SPD_PI.integ = 0.0f; M1_SPD_PI.primed = 0;
	M1_Spd_IqCmd = 0.0f;    M1_Spd_rpm = 0.0f;

	Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
}

/* ============ 自动整定("gt"命令, 2026-11-27; 11-27晚三修) ============
   一条命令重装全流程: 电零位三点校准+Kp/Ki整定+全部入库, 开机直读Flash。
   阶段0 零位: Check_Sensor v3三点对齐(0/120/240°各1.2s保持, 电机步进~4s),
     对齐电压=GT_ZERO_UQ(11-28五修回5V: 四修8V在母线22V/填写15.4失配下实际
     ≈11.4V→2A过流失步, ests全乱; 带不动真根因=物理母线偏低, 已修22V+同步)。
     重测M1_zero_elc_Angle——重装动过磁铁/编码器后零位作废, 本命令就地重标,
     不再需要'gc清记录+烧CONST=0版重校'的旧流程(旧流程已废)。
   阶段1 Kp: 手调规程程序化(定案见记忆hand-tune-pid-procedure):
   阶段1 Kp: Kp=Ki=0起步, Kp×1.35阶梯递增, 每档从静止爬坡到工作转速,
     判据=正向净走5整圈(20480count)期间无停滞(|rpm|<1持续200ms=kick锁死判据)。
     5圈而非单圈: 11-27实测现值Kp0.03能稳转一圈数圈后停滞--单圈会放行坏Kp(用户定案5圈)。
   阶段2 Ki(12-11三修, 圈基判据; 11-27晚二修引入连续活调): 阶段1过档后
     不停机旋着交棒, Ki在运行中直接换(同手调姿势, 免"每档制动重启=反复采
     起步暂态")。每档判据(用户12-11定案): 10rpm下连转10整圈(=1min), 前2圈
     =洗档(integ重建暂态)不计, 第3圈起每圈平均转速(=60s/该圈净走4096count
     耗时, 反向溜车计入耗时->平均如实)都须落在目标±GT_KI_REV_TOL, 8圈全过
     =该档收工; 任一圈出带当场剪断该档(全过门下首败圈已定局, 以免转完10圈
     白等40~90s)。
   阶段2双门(12-12四修): 圈平均单独放行欠速——≈6s低通把秒级dwell(时走
     时停慢走)抹平成带内平均, 12-12台架Ki=0.005首档圈圈带内PASS而电机肉眼
     欠速(用户判"效果不好"), 旧cnt窗回归为第二道门: 洗牌末圈沿起12.5Hz采
     10个瞬时M1_Spd_rpm(0.8s窗), ≥目标个数cnt∈[4,6](用户旧规程原样)先过,
     再逐圈圈平均门; 任一门败当场剪断, 升降向按首败门符号。
   阶段2Ki直算(12-12五修, 用户定案"先试效果"): Kp定案后Ki=kp×GT_KI_KP_RATIO
     直接活设旋着交棒阶段3, 跳过双门扫描(代码保留, GT_KI_CALC=0回退)。
     依据: PI并行式(integ+=Ki·Ts·err)下Ki单位=Kp/s, 比值=1/Ti; 史实定案
     对Ki/Kp≈2.7~3.3(Ti≈0.33s与阶跃响应同量级); 算偏由阶段3体检门拦+精调修。
   基线: M1_Fric_En必须=0(kick会替Kp破摩=掩蔽停滞判据, F0回退对照态), FF用
   当前RAM值(Kp只需扛FF盖不住的残余, 存库的Kp-FF对自洽), 只正向。
   配套: 11-27晚PI的"条件积分冻结"试验已回退为原钳位累积(冻结在超速侧不
   退绕把平衡点锁死在目标上方, 台架5rpm实测锁16rpm), 二修期间整定的数据作废。
   末尾GainStore_Write连阶段0新校的零位(度)一起入库, 下次开机直读免编译。
   Kp失败恢复入口前PI值不入库; Ki失败同样恢复但打印找到的Kp供手调。
   阶段3 阶跃体检+精调(2026-11-30, 用户四判据程序化, 详见阶段3代码块头注):
   Ki档成功后旋着交棒, 10→15→10rpm阶跃测上升/超调/下冲/稳态均值/摆动频率,
   保守精调Ki+Kp×1.35边际试探, 摆动指标只打印绝不动增益(黏滑幅值混淆史)。
   期限: 整段阻塞~4-20min(Kp每败档~5s快败/过档~40-90s(10rpm下爬坡6.3s+5圈30s起)
   +Ki败档~3圈20-40s/过档10圈60-100s×~3-10档+阶段3体检2~5周期×11s),
   zp同款"ISR置标志+主循环消费",
   试跑循环节拍=TIM2_Flag(与fi/主环同源)。 */
#define GT_SPD_RPM        10.0f    /* 整定目标=工作转速(11-28 5->10rpm): 破摩Kp门槛=(静摩-FF)/此值,
                                      err翻倍→门槛减半, 起点/起步窗/钳位点评注联动改 */
#define GT_ZERO_UQ        5.0f     /* 阶段0对齐电压V(11-28五修回5V): 四修8V台架翻车——母线实为22V而
                                      voltage_power_supply填15.4(失配×1.43), 8V命令实际≈11.4V→2A超
                                      采样量程±1.65A→电流削顶转子失步, ests=-85/-6/-126互差~120°校准废。
                                      带不动的真根因=物理母线偏低(用户实测发现), 已修: 电源22V+
                                      FOC_Init同步22V; 5V≈0.9A与11-16~11-27历史校准定案工况一致 */
#define GT_SLEW_RPS       1.58f    /* 目标斜坡rpm/s(=MODE3 SPD_SLEW 5.33e-4/tick×2.96kHz) */
#define GT_TURNS          10        /* Kp判据圈数(用户定案) */
#define GT_TURNS_CNT      (GT_TURNS * 4096)
#define GT_ARM_S          7.5f     /* 起步窗口(11-28随10rpm联动4->7.5): 爬坡10/1.58=6.3s+破摩余量,
                                      之后才判停滞(初段扭矩在建, 误判停滞会杀好Kp) */
#define GT_STALL_RPM      1.0f     /* 停滞=|转速|<此值(kick锁死判据同款) */
#define GT_STALL_S        0.02f     /* 持续200ms=停滞 */
#define GT_RUNAWAY_RPM    60.0f    /* 飞转门: |转速|超此值=速度环正反馈(零位/方向错指纹),
                                      黏滑弹跳史实峰值~16-22rpm, 60不误伤(12-12台架飞转教训) */
#define GT_RUNAWAY_CNT    (-2048)  /* 倒转门: 净进度倒退半圈=同上指纹(蠕动反溜远小此值) */
#define GT_ZERO_SPREAD_MAX 10.0f   /* 零位可信门deg: ests三点环形互差>此值=转子没跟上命令
                                      (拖不动/失步)zero是废值(12-12: 31/150/-92互差120°
                                      →Kp第5档正反馈飞转, "照跑靠Kp全STALL拦"假设证伪) */
#define GT_KP_TMO_S       120.0f   /* 5圈超时: 10rpm理想30s, P欠速(爬得慢)放宽4倍 */
#define GT_KP_FAST_S      85.0f    /* PASS还须够快(12-14七修): 10圈耗时≤此=平均≥7rpm(理想66s+28%裕量);
                                      慢爬过档=SLOW照常升档——12-14台架教训: Kp=0.003蠕爬过10圈,
                                      P阻尼为零全靠Ki硬顶, 后续Ki≤0.035即停/Ki≥0.05即摆(p2p 17rpm),
                                      "能转"与"不摆"窗口为空 */
#define GT_KP_START       0.003f   /* 阶梯起点(11-28随10rpm联动0.006->0.003): 门槛≈(静摩0.19-FF0.13)/
                                      err10rpm≈0.006, 从其下半档起 */
#define GT_KP_MULT        1.35f
#define GT_KP_MAX         1.0f     /* 封顶=Flash护栏GS_KP_MAX(11-28四修0.3->1.0, 重装摩擦大留高档位)。
                                      !!err=10rpm下Kp≥(Iq限幅1.5-FF0.13)/10≈0.14后输出已钳位, 0.14~1.0
                                      档实际同力(多扫的只是饱和区), 加力的真杠杆=IQ_LIMIT_BENCH(1.2->1.5)!! */
#define GT_KI_START       0.005f   /* ×2阶梯: 0.005->0.01->0.02->0.04->0.08->0.16->0.32->0.5 */
#define GT_KI_MULT        2.0f
#define GT_KI_MAX         0.5f     /* =Flash护栏GS_KI_MAX(11-28四修0.3->0.5) */
#define GT_KI_MIN         1e-4f
#define GT_KI_CALC        1       /* 12-12五修(用户定案"先试效果"): Kp定案后Ki直接算出
                                      跳过阶段2扫描, 直算值交阶段3体检门拦错+精调修;
                                      0=回退双门扫描(gt_ki_sweep重新参与编译) */
#define GT_KI_KP_RATIO    3.0f    /* Ki=Kp×此值: PI并行式(integ+=Ki·Ts·err)下Ki单位
                                      =Kp/s, 比值=1/Ti; 史实定案对0.02/0.0074与
                                      0.1/0.03均≈2.7~3.3(Ti≈0.33s, 与阶跃响应rt
                                      同量级); 算偏由阶段3精调(×1.3/×0.7)收敛 */
#define GT_KI_REVS        15      /* Ki每档判据圈数: 10rpm下连转10圈
                                      =1min, 第3圈起每圈平均转速达标才算过; 前2圈
                                      洗牌不计(见GT_KI_REV_SKIP) */
#define GT_KI_REV_SKIP    5       /* 洗牌圈数(替代原10s/8s时间洗牌窗: 2圈@10rpm≈12s
                                      ≥原窗, Ki活换后integ重建暂态冲刷) */
#define GT_KI_REV_TOL     0.5f    /* 每圈平均转速达标带rpm(|rev_rpm-10|≤2): 与阶段3
                                      稳态均值门GT_VFY_MEAN_LIM同宽(黏滑偏置是真
                                      物理); 圈平均≈6s低通, 2~3Hz摆锤整圈抹平 */
#define GT_KI_LOCK_S      2.0f    /* 真锁死早断s: stall≥0.2s只记不打断(P+FF可再破摩
                                      接着跑), 连续2s仍停=锁死, 剪掉剩圈升Ki重试 */
#define GT_SAMPLE_N       10      /* cnt窗(12-12回归旧判据为第二道门): 圈平均≈6s低通
                                      把秒级dwell慢走抹平——12-12台架Ki=0.005首档圈圈
                                      带内PASS而电机肉眼欠速, 圈基判据单独不可用 */
#define GT_SAMPLE_ITV_S   0.08f   /* CSV节拍12.5Hz(2026-10-22超时实测标定), 窗=10×80ms=0.8s */
#define GT_CNT_LO         4       /* 达标计数窗[4,6]=用户"10个数≈5个≥目标": 瞬时
                                      M1_Spd_rpm中位数定位中心速度, 对时走时停敏感 */
#define GT_CNT_HI         6
#define GT_SWEEP_TMO_S    900.0f  /* 阶段2总超时(圈基后每档变长: 败档~3圈20-40s/过档
                                      10圈60-100s, 阶梯+二分最坏~10档) */
#define GT_TRIES_MAX      20      /* Kp阶梯0.003×1.35^19≈0.90触顶需20档(11-28随起点联动, 恰满配额;
                                      0.14后早已同力, 0.90与1.0封顶无物理差别) */

/* 试跑结局 */
#define GT_RUN_OK         0        /* Kp档=5圈完成 */
#define GT_RUN_STALL      1
#define GT_RUN_TMO        2
#define GT_RUN_RUNAWAY    3        /* 飞转/倒转: 零位或方向错, 升Kp无意义须整段ABORT */
#define GT_RUN_ABORT      4        /* 用户串口中止(12-14): 任意行到达, 立即剪出 */
#define GT_RUN_SLOW       5        /* 圈数够但太慢(12-14七修): 无P阻尼的蠕爬档, 升档重试 */

/* 短路制动窗口ms(试跑间/试跑尾/服务首): 撤励+喂AS5600毛刺滤波 */
static void gt_brake(uint16_t ms)
{
	SetPhaseVoltage(0, 0.0f, 0.0f);
	M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);
	{
		uint16_t t;
		for (t = 0; t < ms; t += 5) { (void)M1_electricAngle(); delay_ms(5); }
	}
}

/* ---- gt共享控制流水线(阶段1/2共用, 阶段2旋着交棒须跨函数持状态故file-static) ---- */
static float gt_vd, gt_uq, gt_ang;   /* 输出流水线: 上拍电压+本拍角(防混叠矢量) */
static float gt_ramped;              /* 斜坡目标rpm(阶段1从0爬, 阶段2恒=GT_SPD_RPM) */
static float gt_t;                   /* 阶段内累计时钟s(打印可查采样时刻) */
static uint32_t gt_ts_last;
static uint16_t gt_cnt_last;
static uint8_t  gt_ts_primed;

/* 消费TIM2_Flag执行一拍控制(先出上拍压->采角采流->Park->速度环->双电流环),
   返回1=执行了控制拍(*p_dt出参), 0=标志未置(调用方continue) */
static uint8_t gt_tick(float *p_dt)
{
	float dt;
	if (!TIM2_Flag) return 0;
	TIM2_Flag = 0;
	{
		uint32_t ts_now = SysTick->VAL;
		if (!gt_ts_primed) { gt_ts_last = ts_now; gt_ts_primed = 1; }
		dt = (float)((gt_ts_last - ts_now) & 0xFFFFFF) / 9.0f * 1e-6f;
		gt_ts_last = ts_now;
		if (dt <= 1e-5f || dt > 1e-3f) dt = 3.38e-4f;   /* 护栏: 实测主环节拍(11-24) */
	}
	gt_t += dt;
	SetPhaseVoltage(gt_vd, gt_uq, gt_ang);
	gt_ang = M1_electricAngle();
	GetPhaseCurrent(&Current_Sensor1);
	cal_IdIq(Current_Sensor1.I_a, Current_Sensor1.I_b, gt_ang, &M1_Id_raw, &M1_Iq_raw);
	gt_vd = M1_IdLoop();
	gt_uq = M1_IqLoop(M1_SpdLoop(gt_ramped));
	*p_dt = dt;
	return 1;
}

/* 用户中止判定(12-14): gt阻塞期间收到任意串口非空行=请求中止。
   gt_rx0在GainTune_Service入口快照——'gt'命令本身那行在快照前已计入,
   不会自触发; 中止路径须清M1_Gain_Tune_Req(再发的gt会重新入队, 不清=中止
   完立刻重启的死循环) */
static uint16_t gt_rx0;
static uint8_t gt_kp_margin_done;   /* 阶段3试探已ADOPT过Kp×1.35: 收尾余量跳过Kp(12-14八修) */
static uint8_t gt_user_abort(void)
{
	return (uint16_t)(Serial_RX_Lines - gt_rx0) != 0;
}

/* 从静止起跑前置(阶段1每档): 测速器/斜坡/时钟复位, 圈数基准=当前count */
static void gt_from_rest(void)
{
	M1_Spd_rpm = 0.0f;        /* 测速器从静止重启(残速会污染首窗差分) */
	gt_ramped = 0.0f;
	gt_t = 0.0f;
	gt_cnt_last = M1_count;
}

/* 试跑前置: 写入本档Kp/Ki+清三环积分器(阶段1每档从零态起, fi收尾同款) */
static void gt_arm(float kp, float ki)
{
	M1_SPD_PI.Kp = kp;  M1_SPD_PI.Ki = ki;
	M1_SPD_PI.integ = 0.0f;  M1_SPD_PI.primed = 0;
	M1_ID_PI.integ = 0.0f;   M1_ID_PI.primed = 0;
	M1_IQ_PI.integ = 0.0f;   M1_IQ_PI.primed = 0;
	M1_Spd_IqCmd = 0.0f;
}

/* 阶段1单档试跑(从静止): 5圈不停=PASS。结尾不刹车--过档旋着交棒阶段2, 失败档由
   调用方制动。*turns=净走圈数(打印复核) */
static uint8_t gt_run_kp(float *turns)
{
	float dt, stall_t = 0.0f;
	int32_t prog = 0;
	int d;
	uint8_t status = GT_RUN_TMO;

	gt_from_rest();
	while (1)
	{
		if (!gt_tick(&dt)) continue;
		gt_ramped += GT_SLEW_RPS * dt;
		if (gt_ramped > GT_SPD_RPM) gt_ramped = GT_SPD_RPM;

		/* 净圈数: 每拍差分显式折±2048回绕(4096模)再带符号累加, 反向溜车要扣;
		   !!不能用int16_t强转--那是65536模惯用法, 本编码器4096模上等于没折,
		   每过一圈净计0, prog永不够20480->每档必TIMEOUT(11-27台架锤)!! */
		d = (int)M1_count - (int)gt_cnt_last;
		if (d > 2048)       d -= 4096;
		else if (d < -2048) d += 4096;
		gt_cnt_last = M1_count;
		prog += d;

		/* 停滞: 起步窗口后才开始计(|rpm|<1连续200ms) */
		if (gt_t >= GT_ARM_S)
		{
			if (fabsf(M1_Spd_rpm) < GT_STALL_RPM) stall_t += dt;
			else stall_t = 0.0f;
			if (stall_t >= GT_STALL_S) { status = GT_RUN_STALL; break; }
		}
		/* 飞转/倒转门(起步窗内也生效, 12-12台架教训: 废零位下Kp爬到第5档
		   正反馈飞转, 旧"全STALL自然拦截"假设证伪): |转速|超限或净倒走半圈
		   =零位/方向级错误, 升Kp重试无意义, 剪出ABORT */
		if (fabsf(M1_Spd_rpm) > GT_RUNAWAY_RPM || prog < GT_RUNAWAY_CNT)
		{ status = GT_RUN_RUNAWAY; break; }
		if (gt_user_abort())      { status = GT_RUN_ABORT; break; }   /* 12-14: 任意串口行 */
		if (prog >= GT_TURNS_CNT)
		{ status = (gt_t <= GT_KP_FAST_S) ? GT_RUN_OK : GT_RUN_SLOW; break; }   /* 12-14七修: 慢爬≠过 */
		if (gt_t >= GT_KP_TMO_S)  { status = GT_RUN_TMO; break; }
	} 
	if (turns) *turns = (float)prog / 4096.0f;
	return status;
}

/* 阶段2: Ki连续活调(不停机换Ki)。每档: 活设Ki(不清积分, 同手调姿势, 洗牌圈
   integ自重建)->洗牌末起cnt窗(12.5Hz采10瞬时样本, cnt∈[4,6])先判
   ->洗牌后各判定圈逐圈判平均转速(60s/该圈净走4096count耗时), 两门全过=收工。
   返回1=成功(*p_ki), 0=失败(*p_ki=末试值)。
   12-12五修: GT_KI_CALC=1(直算模式)时整段退出编译, =0恢复双门扫描 */
#if !GT_KI_CALC
static uint8_t gt_ki_sweep(float *p_ki)
{
	static char line[160];
	static float rev[GT_KI_REVS];          /* 逐圈平均rpm(只打印, 人眼判收敛/摆) */
	static float smp[GT_SAMPLE_N];         /* cnt窗瞬时rpm(12-12回归, 旧判据) */
	float ki = GT_KI_START, ki_lo = 0.0f, ki_hi = 0.0f, next;
	float dt, stall_t = 0.0f, t_rev = 0.0f, samp_t = 0.0f;
	int i, n_rev = 0, n_j = 0, fail_rev = 0, fail_hi = 0, len, seg;
	int n_smp = 0, n_ok = 0;
	int32_t prog = 0, d;
	uint16_t cnt_last;
	uint8_t stall_hit, lock_hit, done, in_sample, fail_cnt;

	gt_t = 0.0f;                    /* 阶段2时钟重置: 打印t列=阶段累计可查 */
	gt_ramped = GT_SPD_RPM;         /* 旋着交棒: 斜坡目标直接=工作转速 */

	for (seg = 0; seg < GT_TRIES_MAX; seg++)
	{
		M1_SPD_PI.Ki = ki;          /* 活调: 不清积分, 前2圈洗牌让integ重建 */
		t_rev = 0.0f; stall_t = 0.0f; samp_t = 0.0f; prog = 0;
		n_rev = 0; n_j = 0; fail_rev = 0; fail_hi = 0;
		n_smp = 0; n_ok = 0; in_sample = 0; fail_cnt = 0;
		stall_hit = 0; lock_hit = 0; done = 0;
		cnt_last = M1_count;

		while (1)
		{
			if (!gt_tick(&dt)) continue;
			t_rev += dt;

			/* 净圈进度: 每拍差分显式折±2048回绕(4096模)带符号累加(同gt_run_kp,
			   !!int16强转=65536模在此等于没折, 见其注), 反向溜车扣进度->
			   进圈耗时如实反映净平均转速 */
			d = (int32_t)M1_count - (int32_t)cnt_last;
			if (d > 2048)       d -= 4096;
			else if (d < -2048) d += 4096;
			cnt_last = M1_count;
			prog += d;

			/* cnt窗采样(12-12回归旧判据原样): 洗牌末圈沿启动, 12.5Hz采10个
			   瞬时M1_Spd_rpm(0.8s窗); 与圈计数并行不互锁(0.8s@10rpm只走
			   ~0.13圈撞不上圈沿); cnt出[4,6]当场剪断, 方向=cnt符号 */
			if (in_sample && n_smp < GT_SAMPLE_N)
			{
				samp_t += dt;
				if (samp_t >= GT_SAMPLE_ITV_S)
				{
					samp_t = 0.0f;
					smp[n_smp++] = M1_Spd_rpm;
					if (n_smp >= GT_SAMPLE_N)
					{
						for (i = 0, n_ok = 0; i < n_smp; i++)
							if (smp[i] >= GT_SPD_RPM) n_ok++;   /* ≥目标都算达标 */
						if (n_ok < GT_CNT_LO || n_ok > GT_CNT_HI)
						{ fail_cnt = 1; fail_hi = (n_ok > GT_CNT_HI); break; }
					}
				}
			}

			/* 停滞: ≥0.2s只记不打断(P+FF可再破摩接着跑, 短暂粘滞本就被
			   圈平均吸收); 连续GT_KI_LOCK_S=真锁死, 剪掉剩圈免空等到超时 */
			if (fabsf(M1_Spd_rpm) < GT_STALL_RPM) stall_t += dt;
			else                                   stall_t = 0.0f;
			if (!stall_hit && stall_t >= GT_STALL_S) stall_hit = 1;
			if (stall_t >= GT_KI_LOCK_S) { lock_hit = 1; break; }

			/* 进圈沿: 净走满4096count=1圈; 洗牌末圈沿顺手启动cnt窗; 第3圈起
			   才判圈平均, 任一圈出带当场剪断(全过门下首败圈已定局,
			   免转完10圈白等40~90s) */
			if (prog >= (int32_t)(n_rev + 1) * 4096)
			{
				n_rev++;
				if (n_rev == GT_KI_REV_SKIP) { in_sample = 1; samp_t = 0.0f; }
				if (n_rev > GT_KI_REV_SKIP)
				{
					rev[n_j++] = 60.0f / t_rev;
					if (rev[n_j - 1] < GT_SPD_RPM - GT_KI_REV_TOL)
					{ fail_rev = n_rev; fail_hi = 0; }
					else if (rev[n_j - 1] > GT_SPD_RPM + GT_KI_REV_TOL)
					{ fail_rev = n_rev; fail_hi = 1; }
				}
				t_rev = 0.0f;
				if (fail_rev || n_rev >= GT_KI_REVS) { done = 1; break; }
			}
			if (gt_t >= GT_SWEEP_TMO_S) break;   /* 总超时: 按已完  成圈处置 */
		}

		{
			char tag[12];
			if (done && !fail_rev) sprintf(tag, "PASS%d", GT_KI_REVS);
			else if (fail_cnt)     sprintf(tag, "FAILcnt-%s", fail_hi ? "hi" : "lo");
			else if (fail_rev)     sprintf(tag, "FAIL%s@%d", fail_hi ? "hi" : "lo", fail_rev);
			else if (lock_hit)     sprintf(tag, "LOCK");
			else                   sprintf(tag, "TMO");
			len = sprintf(line, "# gt: Ki=%.4f t=%.0fs rev=%d %s |",
			              (double)ki, (double)gt_t, n_rev, tag);
		}
		for (i = 0; i < n_j && len < 135; i++)
			len += sprintf(line + len, " %.1f", (double)rev[i]);
		if (n_smp >= GT_SAMPLE_N && len < 120)
			len += sprintf(line + len, " | cnt=%d/%d:", n_ok, GT_SAMPLE_N);
		for (i = 0; i < n_smp && len < 135; i++)
			len += sprintf(line + len, " %.1f", (double)smp[i]);
		len += sprintf(line + len, "%s\n", stall_hit ? " (stall)" : "");
		Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);

		if (done && !fail_rev)
		{ *p_ki = ki; return 1; }                            /* 判定圈全过+cnt带内: 收工 */

		if (!done && !fail_rev && !fail_cnt) { *p_ki = ki; return 0; }  /* 总超时圈不满: 撤 */

		if (!fail_hi)
		{   /* 欠速/锁死/cnt<4(首败门低于): 升Ki */
			if (ki >= GT_KI_MAX) { *p_ki = ki; return 0; }  /* 顶格仍欠: FF/摩擦失配 */
			ki_lo = ki;
			next = (ki_hi > 0.0f) ? sqrtf(ki_lo * ki_hi) : ki * GT_KI_MULT;
			if (next > GT_KI_MAX) next = GT_KI_MAX;
		}
		else
		{   /* 过速/cnt>6(首败门高于带): 降Ki */
			ki_hi = ki;
			next = (ki_lo > 0.0f) ? sqrtf(ki_lo * ki_hi) : ki * 0.6f;
			if (next < GT_KI_MIN) { *p_ki = ki; return 0; }
		}
		if (fabsf(next - ki) < ki * 0.02f) break;            /* 阶梯收敛仍不达标 */
		ki = next;
	}
	*p_ki = ki;
	return 0;
}
#endif /* !GT_KI_CALC */

/* ============ 阶段3: 阶跃体检+精调(2026-11-30) ============
   用户四判据的程序化落地(阶跃响应/稳态误差/极低速平滑/振荡分析):
   - 测试一 阶跃: 10→15→10rpm阶跃, kHz级采样测上升时间/峰值超调/调节时间;
   - 测试二 稳态误差: 下阶跃后2s稳态窗~6000原始样本均值(标准误~0.01rpm,
     量化免疫)——判Ki是否欠;
   - 测试三 极低速: 本系统工作点10rpm本就在黏滑区, 等价物=停滞判据+
     摆动指标(只打印不设门);
   - 测试四 振荡: 板上不做FFT(RAM/CPU不划算), 迟滞过零计数→频率估计+
     峰峰, 12.5Hz CSV可离线FFT(只打印+分类提示)。
   一个体检周期11s: WASH洗牌3s(活换增益后换挡暂态冲刷)→UP上阶跃4s(测
   上升/峰值超调; !!从未进带=NORAISE中止, 防"阶跃没被执行也假PASS"——
   系统卡在10rpm无视阶跃时四门全绿)→DNT下暂态2s(测下冲=integ退绕深度)
   →DNS稳态2s(均值/峰峰/摆动频率)。
   噪声对策: 极值/进带/过零用4拍boxcar平滑(白噪σ减半, 对2-3Hz摆锤无
   衰减), 比门前再扣噪声折扣GT_VFY_N_SLACK——4s窗极值高估~3.5σ≈1~3rpm,
   与3rpm门同量级, 不扣则首轮假FAIL空转三轮; 均值用原始值(噪声免疫)。
   保守精调(用户定案): 只在无歧义信号上动Ki——OS超门=windup型降Ki
   (但mE<-0.5=欠速主导升Ki, both-fail按符号选向), 仅均值超门=按符号
   升降; !!摆动绝不动增益(黏滑史实: 5rpm下10样本极差恒10~22rpm, 幅值
   门必误判, "极差≤5"门全档被拒已删)。变差判据=J归一化max+0.3裕度
   (假变好只多花一轮有界, 假变差错杀好值, 阈值取宽偏不回退)。
   Kp边际试探: 精调PASS后Kp×1.35一轮(阶段1Kp=破摩门槛×1.2接近最小
   可用无裕量, 防"过5圈后停滞"史实); 采纳判据=PASS且wob_p2p相对差
   ≤+2rpm——同装配秒级间隔两配置之差, 黏滑混淆抵消(绝对值有混淆,
   相对差没有)。
   停滞/未起/超时/故障统一ABORT: 回退最后好值, 外层照常入库(阶段0~2
   值仍可信)。!!入口严禁gt_arm/清积分: 交棒integ正处于10rpm平衡点,
   清了首周期测的是积分重建暂态全废; Ki/Kp一律活换(阶段2姿势), 收尾
   清积分属外层入库路径的gt_arm。打印只在周期边界(≥3s间隔), tick循环
   内禁打印(帧发送阻塞~9ms/百字符会冻结控制拍); 调试行统一A5/5A帧封装
   (Serial_SendFrameBuf, 上位机按帧切分, 2026-11-30), CSV遥测保持裸文本。 */
#define GT_VFY_STEP_RPM    5.0f    /* 阶跃幅度(10→15→10): 15>黏滑区(~4rpm)保真, err5<积分钳位25全程参与 */
#define GT_VFY_WASH_S      3.0f    /* 每周期洗牌窗: 活换Ki/Kp后换挡暂态冲刷(integ不清, 平衡点由摩擦定不变) */
#define GT_VFY_UP_S        4.0f    /* 上阶跃窗: 暂态+稳态(含2-3Hz摆锤两个周期; Ki偏低残差也在此窗暴露) */
#define GT_VFY_DN_S        4.0f    /* 下阶跃窗: 前2s暂态(下冲OS_dn)+后2s稳态(均值/摆动) */
#define GT_VFY_MEAN_LIM    2.0f    /* 稳态均值门rpm: ~6000原始样本标准误~0.01rpm噪声免疫, 黏滑偏置是真物理 */
#define GT_VFY_OSUP_LIM    3.0f    /* 上超调门(平滑+扣噪后等效真值2.5): 与OSDN分列, 台架判读后可单放宽 */
#define GT_VFY_OSDN_LIM    3.0f    /* 下冲门: 本质=integ退绕深度, Kp=阶段1最小可用时结构性偏深, 恒4~6则放宽5~6 */
#define GT_VFY_N_SLACK     0.5f    /* 噪声折扣: 4拍boxcar后4s窗极值残余高估~0.5rpm, 比门前扣除 */
#define GT_VFY_BAND_RPM    2.0f    /* 进带带宽(15±2): >2×平滑噪声rms, 10rpm侧不会假触发首进带 */
#define GT_VFY_SMOOTH_N    4       /* boxcar拍数(~1.35ms@2.96kHz): 白噪σ减半, 对2-3Hz摆锤无衰减 */
#define GT_VFY_XHYST_RPM   1.2f    /* 摆动过零迟滞: >LPF后噪声rms上沿(指标只打印不进门, 取宽) */
#define GT_VFY_J_SLACK     0.3f    /* 变差判据裕度: J归一化max, 吸收残余噪声+黏滑秒级波动, 偏宽防误回退好值 */
#define GT_VFY_REFINE_MAX  3       /* 精调轮上限(每轮=洗牌3s+体检11s, 最坏+40s) */
#define GT_VFY_TMO_S       120.0f  /* 阶段3总超时(实际最多5周期+预测拍≈56s, 防状态机挂死永阻塞主循环) */
#define GT_KI_UP_MULT      1.3f    /* 精调升Ki: 欠速型(mE<0) */
#define GT_KI_DN_MULT      0.7f    /* 精调降Ki: windup型(OS超门/mE≥0) */
#define GT_KP_PROBE_MULT   1.35f   /* Kp边际试探倍率(=阶段1阶梯比, 一档边际) */
#define GT_PROBE_WOB_SLACK 2.0f    /* 试探wob_p2p容许增量: 相对差判据(黏滑混淆抵消)+噪声余量 */
#define GT_VFY_CSV         1       /* 1=体检期发CSV波形(12.5Hz, VOFA看阶跃跟随=测试一), 0=只打#行 */

/* 体检指标(全流式O(1)计算, 无样本缓冲) */
struct GT_Vfy {
	float mean_err;    /* 稳态窗误差均值rpm(原始值, 噪声免疫) */
	float os_up;       /* 上阶跃峰值超调rpm(平滑峰-15-噪声折扣, ≥0) */
	float os_dn;       /* 下阶跃下冲rpm(10-平滑谷-折扣, ≥0; 本质=integ退绕深度) */
	float rise_s;      /* 上升时间: 首次进15±band(仅打印) */
	float settle_s;    /* 调节时间: 最后离开band时刻(仅打印) */
	float wob_p2p;     /* 稳态窗平滑峰峰rpm(只打印, 黏滑混淆不进门) */
	float wob_freq;    /* 摆动频率Hz=方向反转数/(2×窗)(只打印) */
	uint8_t rise_ok;   /* 上窗进过band(0=阶跃没被执行) */
	uint8_t stall;     /* 停滞ABORT */
	uint8_t tmo;       /* 阶段3总超时ABORT */
	uint8_t fault;     /* DRV故障/摩擦包中途被开ABORT */
};

#define GT_VFY_PASS   0   /* 三门全过 */
#define GT_VFY_FAIL   1   /* 指标超门(可精调) */
#define GT_VFY_ABORT  2   /* 停滞/未起/超时/故障: 中止精调回退好值, 外层照常入库 */

static char gt_vline[128];   /* 阶段3打印行缓冲: static(发送跨函数返回, 栈buffer会被
                               覆写——11-17四号案同源); 帧发送Serial_SendFrameBuf阻塞
                               发完才返回, 复用前无需再等TXE(gt_tx_wait已删) */

/* 归一化品质标量J=max(|mE|/门, OSu/门, OSd/门): J≤1即PASS, 跨轮可比(变差判据用) */
static float gt_vfy_J(const struct GT_Vfy *v)
{
	float j = 0.0f, t;
	if (!v) return 1e9f;
	t = fabsf(v->mean_err) / GT_VFY_MEAN_LIM; if (t > j) j = t;
	t = v->os_up / GT_VFY_OSUP_LIM;           if (t > j) j = t;
	t = v->os_dn / GT_VFY_OSDN_LIM;           if (t > j) j = t;
	return j;
}

/* 体检行标签: ABORT按flag分类(STALL/TMO/FAULT/NORAISE), FAIL按超门项分类 */
static const char *gt_vfy_tag(uint8_t st, const struct GT_Vfy *v)
{
	uint8_t mean_bad, os_bad;
	if (st == GT_VFY_PASS) return "PASS";
	if (v->stall) return "STALL";
	if (v->tmo)   return "TMO";
	if (v->fault) return "FAULT";
	if (st == GT_VFY_ABORT) return "NORAISE";   /* 无其余flag的ABORT=上窗从未进带 */
	mean_bad = (uint8_t)(fabsf(v->mean_err) > GT_VFY_MEAN_LIM);
	os_bad   = (uint8_t)(v->os_up > GT_VFY_OSUP_LIM || v->os_dn > GT_VFY_OSDN_LIM);
	if (mean_bad && os_bad) return "FAIL(mE+OS)";
	if (mean_bad)           return "FAIL(mE)";
	if (os_bad)             return "FAIL(OS)";
	return "FAIL";
}

/* 体检结果行: "# gt: vfy_n Ki=.. mE=.. OSu=.. OSd=.. rt=.. st=.. p2p=.. w=..Hz <tag>" */
static void gt_vfy_print(int cyc, float ki, const struct GT_Vfy *v, const char *tag)
{
	int len;
len = sprintf(gt_vline, "# gt: vfy%d Ki=%.4f mE=%+.1f OSu=%.1f OSd=%.1f rt=%.1f st=%.1f p2p=%.1f w=%.1fHz %s\n",
	              cyc, (double)ki, (double)v->mean_err, (double)v->os_up, (double)v->os_dn,
	              (double)v->rise_s, (double)v->settle_s, (double)v->wob_p2p,
	              (double)v->wob_freq, tag);
	Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
}

/* 一个完整体检周期(洗牌3s+上4s+下4s=11s): 唯一等待点gt_tick, 每拍流式更新指标。
   相位: WASH(10rpm洗牌)→UP(阶跃15: 上升/峰值)→DNT(阶跃10: 下冲谷)→DNS(10稳态:
   均值/峰峰/摆动频率)。返回PASS/FAIL/ABORT; ABORT时out为部分窗数据, tag自证。
   !!极值各用各的窗口种子(DNT的trough与DNS的wmin是两个变量, DNT结束即冻结,
   DNS续写会把OS_dn撑成全周期极差); !!先gt_tick再读M1_Spd_rpm(它在本拍
   M1_SpdLoop内才刷新, 读反拿到上拍旧值一拍)。 */
static uint8_t gt_vfy_cycle(struct GT_Vfy *out)
{
	float sm_buf[GT_VFY_SMOOTH_N];      /* boxcar环形缓冲(极值/进带/过零用) */
	float sm_sum = 0.0f, sm_rpm;
	float t_ph = 0.0f, stall_t = 0.0f, dt, t_dns = 0.0f;
	float peak = 0.0f, trough = 0.0f, wmin = 0.0f, wmax = 0.0f;
	float tgt_up = GT_SPD_RPM + GT_VFY_STEP_RPM;
	float rise_s = 0.0f, settle_s = 0.0f, esum = 0.0f;
	int en = 0, xcount = 0, xstate = 0;
	uint8_t sm_cnt = 0, sm_i = 0, ph = 0, entered = 0;   /* ph: 0=WASH 1=UP 2=DNT 3=DNS */

	out->mean_err = out->os_up = out->os_dn = 0.0f;
	out->rise_s = out->settle_s = out->wob_p2p = out->wob_freq = 0.0f;
	out->rise_ok = out->stall = out->tmo = out->fault = 0;

	gt_ramped = GT_SPD_RPM;             /* 洗牌相位=交棒转速(10rpm) */

	while (1)
	{
		if (!gt_tick(&dt)) continue;
		t_ph += dt;

		/* 4拍boxcar平滑(先推进窗口再取均值; 未满4拍用部分均值, 仅前3拍) */
		if (sm_cnt < GT_VFY_SMOOTH_N) sm_cnt++;
		else                          sm_sum -= sm_buf[sm_i];
		sm_buf[sm_i] = M1_Spd_rpm;
		sm_sum += M1_Spd_rpm;
		if (++sm_i >= GT_VFY_SMOOTH_N) sm_i = 0;
		sm_rpm = sm_sum / (float)sm_cnt;

#if GT_VFY_CSV
		SendDataPacket();               /* CSV波形: 内部300分频自成12.5Hz节拍 */
#endif

		/* 停滞(kick锁死判据同款): 工作点上|rpm|<1只可能是真停 */
		if (fabsf(M1_Spd_rpm) < GT_STALL_RPM) stall_t += dt;
		else                                   stall_t = 0.0f;
		if (stall_t >= GT_STALL_S) { out->stall = 1; break; }

		if (gt_t >= GT_VFY_TMO_S)       { out->tmo = 1;   break; }   /* 阶段3总超时 */
		if (gt_user_abort())            { out->tmo = 1;   break; }   /* 12-14: 用户中止, 复用TMO路径(阶段3回退好值) */
		if (M1_DRV_Fault || M1_Fric_En) { out->fault = 1; break; }   /* kick会替Kp破摩, 体检数据作废 */

		if (ph == 0)       /* ---- WASH: 洗牌(换挡暂态冲刷) ---- */
		{
			if (t_ph >= GT_VFY_WASH_S)
			{
				ph = 1; t_ph = 0.0f;
				entered = 0; peak = -1000.0f; rise_s = settle_s = 0.0f;
				gt_ramped = tgt_up;        /* !!上阶跃指令(瞬时跳变, 不斜坡) */
			}
		}
		else if (ph == 1) /* ---- UP: 上升/峰值超调/最后离带 ---- */
		{
			if (!entered && fabsf(sm_rpm - tgt_up) <= GT_VFY_BAND_RPM)
			{ entered = 1; rise_s = t_ph; }
			if (sm_rpm > peak) peak = sm_rpm;
			if (entered && fabsf(sm_rpm - tgt_up) > GT_VFY_BAND_RPM) settle_s = t_ph;
			if (t_ph >= GT_VFY_UP_S)
			{
				if (!entered)
				{   /* 阶跃没被执行: 指标无意义中止(防卡在10rpm也假PASS) */
					out->rise_ok = 0;
					return GT_VFY_ABORT;
				}
				out->rise_ok = 1;
				out->os_up = peak - tgt_up - GT_VFY_N_SLACK;
				if (out->os_up < 0.0f) out->os_up = 0.0f;
				ph = 2; t_ph = 0.0f; trough = 1000.0f;
				gt_ramped = GT_SPD_RPM;    /* !!下阶跃指令 */
			}
		}
		else if (ph == 2) /* ---- DNT: 下冲谷值(窗口末冻结, DNS不续写) ---- */
		{
			if (sm_rpm < trough) trough = sm_rpm;
			if (t_ph >= GT_VFY_DN_S * 0.5f)
			{
				out->os_dn = GT_SPD_RPM - trough - GT_VFY_N_SLACK;
				if (out->os_dn < 0.0f) out->os_dn = 0.0f;
				ph = 3; t_ph = 0.0f; t_dns = 0.0f;
				wmin = 1000.0f; wmax = -1000.0f;
				xstate = 0; xcount = 0; esum = 0.0f; en = 0;
			}
		}
		else               /* ---- DNS: 稳态均值/峰峰/摆动频率 ---- */
		{
			esum += M1_Spd_rpm - GT_SPD_RPM;    /* 均值用原始值(标准误~0.01rpm) */
			en++;
			t_dns += dt;
			if (sm_rpm < wmin) wmin = sm_rpm;
			if (sm_rpm > wmax) wmax = sm_rpm;
			/* 迟滞过零计方向反转(一摆动周期=2反转), 初态只锁存不计数 */
			if (xstate == 0)
			{
				if (sm_rpm > GT_SPD_RPM + GT_VFY_XHYST_RPM)      xstate = 1;
				else if (sm_rpm < GT_SPD_RPM - GT_VFY_XHYST_RPM) xstate = -1;
			}
			else if (xstate == -1 && sm_rpm > GT_SPD_RPM + GT_VFY_XHYST_RPM)
			{ xstate = 1; xcount++; }
			else if (xstate == 1 && sm_rpm < GT_SPD_RPM - GT_VFY_XHYST_RPM)
			{ xstate = -1; xcount++; }

			if (t_ph >= GT_VFY_DN_S * 0.5f)
			{
				out->mean_err = esum / (float)en;
				out->wob_p2p  = wmax - wmin;
				out->wob_freq = (xcount >= 2 && t_dns > 0.1f)
				              ? (float)xcount / (2.0f * t_dns) : 0.0f;
				out->rise_s = rise_s; out->settle_s = settle_s;
				if (fabsf(out->mean_err) <= GT_VFY_MEAN_LIM
				    && out->os_up <= GT_VFY_OSUP_LIM
				    && out->os_dn <= GT_VFY_OSDN_LIM)
					return GT_VFY_PASS;
				return GT_VFY_FAIL;
			}
		}
	}
	/* ABORT公共出口(停滞/超时/故障): 填已测部分窗, tag按flags分类 */
	out->rise_s = rise_s; out->settle_s = settle_s;
	return GT_VFY_ABORT;
}

/* 阶段3主体: 体检→保守精调(≤3轮)→Kp边际试探; 就地更新p_kp/p_ki所指值供
   外层入库/gt_arm。入口电机正10rpm旋着(阶段2交棒)——!!严禁gt_arm/清积分。 */
static void gt_phase3(float *p_kp, float *p_ki)
{
	struct GT_Vfy v;
	float kp = *p_kp, ki = *p_ki;
	float ki_prev, ki_next, ki_best, J_prev = 0.0f, J_best = 0.0f, J = 0.0f;
	float p2p_base = 0.0f, kp_p, tick_us;
	int r, n_cyc = 0, len;
	uint8_t st, os_bad, up;

	/* 实测控制节拍(50拍≈17ms, 闭环10rpm无扰动): 头部行打印——量化两说
	   (窗7.8ms→1.9rpm/LSB vs 节拍338µs→5.4rpm/LSB)台架一锤定音 */
	{
		float dts = 0.0f;
		int i = 0;
		while (i < 50)
		{
			float d;
			if (gt_tick(&d)) { dts += d; i++; }
		}
		tick_us = dts / 50.0f * 1e6f;
	}
	gt_t = 0.0f;                     /* 阶段3总超时基准 */

len = sprintf(gt_vline, "# gt: p3 step=+/-%.0frpm gates mE<=%.1f OSu<=%.1f OSd<=%.1f tick=%.0fus (%.0fs/cyc)\n",
	              (double)GT_VFY_STEP_RPM, (double)GT_VFY_MEAN_LIM, (double)GT_VFY_OSUP_LIM,
	              (double)GT_VFY_OSDN_LIM, (double)tick_us,
	              (double)(GT_VFY_WASH_S + GT_VFY_UP_S + GT_VFY_DN_S));
	Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);

	/* 周期1: 体检阶段2交棒值 */
	st = gt_vfy_cycle(&v); n_cyc++;
	ki_prev = ki_best = ki;
	J_prev = J_best = gt_vfy_J(&v);
	gt_vfy_print(n_cyc, ki, &v, gt_vfy_tag(st, &v));

	/* 保守精调: 只在无歧义信号上动Ki(超调/稳态均值), 摆动只打印绝不动增益 */
	for (r = 1; r <= GT_VFY_REFINE_MAX && st == GT_VFY_FAIL; r++)
	{
		os_bad = (uint8_t)(v.os_up > GT_VFY_OSUP_LIM || v.os_dn > GT_VFY_OSDN_LIM);
		/* 选向: OS超门=windup型降Ki, 但mE<-0.5=欠速主导(升Ki);
		   仅mE超门=按符号(欠速升/超速降) */
		if (os_bad) up = (uint8_t)(v.mean_err < -0.5f);
		else        up = (uint8_t)(v.mean_err < 0.0f);
		ki_next = up ? ki * GT_KI_UP_MULT : ki * GT_KI_DN_MULT;
		if ((up && ki_next > GT_KI_MAX) || (!up && ki_next < GT_KI_MIN))
		{
len = sprintf(gt_vline, "# gt: tune stop: Ki=%.4f at %s limit\n",
			              (double)ki, up ? "UPPER" : "LOWER");
			Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
			break;
		}
		if (fabsf(ki_next - ki) < 1e-6f) break;   /* 钳位无进展, 静默收口 */

len = sprintf(gt_vline, "# gt: tune r=%d mE=%+.1f -> Ki %.4f->%.4f (%s, J=%.2f)\n",
		              r, (double)v.mean_err, (double)ki, (double)ki_next,
		              up ? "up" : "dn", (double)gt_vfy_J(&v));
		Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);

		M1_SPD_PI.Ki = ki_next;       /* 活换不清积分(阶段2姿势) */
		ki_prev = ki; ki = ki_next;

		st = gt_vfy_cycle(&v); n_cyc++;
		J = gt_vfy_J(&v);
		gt_vfy_print(n_cyc, ki, &v, gt_vfy_tag(st, &v));
		if (st == GT_VFY_ABORT) break;
		if (J > J_prev + GT_VFY_J_SLACK)
		{   /* 变差: 回退上一轮(裕度偏宽防误杀好值, 假变好只多花一轮有界) */
			ki = ki_prev; M1_SPD_PI.Ki = ki_prev;
len = sprintf(gt_vline, "# gt: worse J=%.2f>%.2f+%.1f -> keep Ki=%.4f\n",
			              (double)J, (double)J_prev, (double)GT_VFY_J_SLACK, (double)ki);
			Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
			break;
		}
		J_prev = J;
		if (J < J_best) { J_best = J; ki_best = ki; }
	}

	/* 收口: 装历史最优(未全PASS也装best; ABORT同样回退best走外层入库) */
	if (ki != ki_best)
	{
		ki = ki_best; M1_SPD_PI.Ki = ki_best;
len = sprintf(gt_vline, "# gt: keep-best Ki=%.4f J=%.2f\n",
		              (double)ki, (double)J_best);
		Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
	}

	/* Kp边际试探: 仅精调以PASS收尾才做(基准p2p=最后PASS周期, 同装配秒级
	   间隔的相对差, 黏滑混淆抵消——绝对值有混淆相对差没有) */
	if (st != GT_VFY_PASS)
	{
len = sprintf(gt_vline, "# gt: probe skip (refine not passed)\n");
		Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
	}
	else if (kp * GT_KP_PROBE_MULT > GT_KP_MAX)
	{
len = sprintf(gt_vline, "# gt: probe skip (Kp cap %.2f)\n", (double)GT_KP_MAX);
		Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
	}
	else
	{
		kp_p = kp * GT_KP_PROBE_MULT;
		p2p_base = v.wob_p2p;         /* 基准=最后PASS周期 */
		M1_SPD_PI.Kp = kp_p;          /* 活换 */
		st = gt_vfy_cycle(&v); n_cyc++;
		gt_vfy_print(n_cyc, ki, &v, gt_vfy_tag(st, &v));
		if (st == GT_VFY_PASS && v.wob_p2p <= p2p_base + GT_PROBE_WOB_SLACK)
		{
			kp = kp_p;                /* 采纳: 摩擦裕量(防"过5圈后停滞"史实) */
			gt_kp_margin_done = 1;    /* 已×1.35: 收尾余量跳过Kp免双重放大(12-14八修) */
len = sprintf(gt_vline, "# gt: probe Kp=%.4f p2p=%.1f(%+.1f) ADOPT\n",
			              (double)kp, (double)v.wob_p2p, (double)(v.wob_p2p - p2p_base));
			Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
		}
		else
		{
			M1_SPD_PI.Kp = kp;        /* 回退: 测速滞后摆锤(2-3Hz)或体检变差 */
len = sprintf(gt_vline, "# gt: probe Kp=%.4f p2p=%.1f(%+.1f) REJECT (keep %.4f)\n",
			              (double)kp_p, (double)v.wob_p2p, (double)(v.wob_p2p - p2p_base), (double)kp);
			Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
		}
	}

	*p_kp = kp;
	*p_ki = ki;
len = sprintf(gt_vline, "# gt: p3 done Kp=%.4f Ki=%.4f (%d cyc, %.0fs)\n",
	              (double)kp, (double)ki, n_cyc, (double)gt_t);
	Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
}

/* ============ 阶段2.5: 丝滑门Ki递升(2026-12-14六修, 用户定案) ============
   Ki=Kp×3直算是"先试效果"的猜测值, 无运行质量验证——加"运行丝滑"门把Ki
   喂到稳: 10rpm恒转测量窗内, 测速采样|rpm-tgt|≤GT_SILKY_TOL的占比≥
   GT_SILKY_FRAC=丝滑(用户定义"转速基本都在目标转速左右"的程序化; 占比
   门同时抓欠速出带与摆动出带, 比均值门严)。不丝滑且欠速主导(误差均值<
   0=dwell/黏滑欠喂指纹, 12-11圈平均教训同源)→Ki×2活设重测, 顶格
   GT_KI_MAX收手; 过速/摆动型(mE≥0)不振——升Ki只会更糟, 保持现值交
   阶段3精调(×0.7降Ki路径)处置。姿势: 阶段2同款活换不清积分(交棒integ
   在10rpm平衡点, 清了测的是积分重建暂态); 每轮=WASH冲刷+测量窗;
   采样0.1s分频(≈10Hz, 测速LPF 8ms下样本独立)。飞转/停滞/故障护栏
   同阶段1/3; 打印只在轮边界(tick循环内禁打印, 帧阻塞~9ms冻结控制拍)。 */
#define GT_SILKY_TOL      2.0f    /* 带半宽rpm: 与稳态均值门GT_VFY_MEAN_LIM同宽(10±2) */
#define GT_SILKY_FRAC     0.90f   /* 丝滑门: 窗内≥90%采样在带内="基本都在目标左右" */
#define GT_SILKY_WIN_S    10.0f   /* 测量窗s: 10rpm≈1.7圈, 盖住圈级黏滑dwell周期 */
#define GT_SILKY_WASH_S   3.0f    /* 活设Ki后冲刷窗(=GT_VFY_WASH_S量级, try1兼直算后到位) */
#define GT_SILKY_MULT     2.0f    /* 欠速升Ki倍率 */
#define GT_MARGIN_KP_MULT 1.95f   /* 收尾余量(12-14八修, 用户定案"整定完Kp/Ki都加点值"): Kp×一档台阶
                                     ("过圈后停滞"史实+本机P阻尼是黏滑摆短板); 阶段3试探已ADOPT过则跳过免双重 */
#define GT_MARGIN_KI_MULT 1.20f   /* Ki保守+20%(不加满: Ki过高正是摆动驱动, 黏滑系统留收敛余地) */
#define GT_SILKY_MAX_TRY  4       /* 轮上限(基线+升3; 实际Ki先顶GT_KI_MAX=0.5更早) */

static void gt_silky_raise(float *p_ki)
{
	float ki_good = *p_ki, ki_try = *p_ki, next;
	float dt, t_ph, t_smp, esum, mn, mx, stall_t;
	int n, n_ok, len, try_i;
	uint8_t ph, stall, stop;

	for (try_i = 1; try_i <= GT_SILKY_MAX_TRY; try_i++)
	{
		t_ph = t_smp = esum = stall_t = 0.0f;
		mn = 1e9f; mx = -1e9f;
		n = n_ok = 0;
		ph = 0; stall = 0; stop = 0;
		M1_SPD_PI.Ki = ki_try;      /* 活换不清积分(阶段2姿势) */
		gt_ramped = GT_SPD_RPM;
		while (!stop)
		{
			if (!gt_tick(&dt)) continue;
			t_ph += dt;
#if GT_VFY_CSV
			SendDataPacket();       /* CSV波形: 内部300分频自成12.5Hz节拍(丝滑全程可视) */
#endif
			if (fabsf(M1_Spd_rpm) > GT_RUNAWAY_RPM)
			{   /* 飞转=本档Ki失稳(速度环正反馈): 回退最近整窗稳值交阶段3 */
				M1_SPD_PI.Ki = ki_good;
				*p_ki = ki_good;
	len = sprintf(gt_vline, "# gt: silky%d Ki=%.4f RUNAWAY -- revert %.4f\n",
	              try_i, (double)ki_try, (double)ki_good);
	Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
				return;
			}
			if (M1_DRV_Fault || M1_Fric_En)
			{   /* 故障/kick包: 保持现值交阶段3(判据同源, 其会ABORT) */
				*p_ki = ki_try;
	len = sprintf(gt_vline, "# gt: silky%d Ki=%.4f FAULT/FRIC -- keep\n",
	              try_i, (double)ki_try);
	Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
				return;
			}
			if (gt_user_abort()) { *p_ki = ki_try; return; }   /* 12-14: 用户中止(外层统一出口) */
			if (fabsf(M1_Spd_rpm) < GT_STALL_RPM) stall_t += dt;
			else                                   stall_t = 0.0f;
			if (stall_t >= GT_STALL_S) { stall = 1; break; }   /* 窗提前断 */

			if (ph == 0)       /* WASH: 换Ki暂态冲刷 */
			{
				if (t_ph >= GT_SILKY_WASH_S) { ph = 1; t_ph = 0.0f; }
			}
			else              /* MEAS: 0.1s分频采样(带内计数+误差和+极值) */
			{
				t_smp += dt;
				if (t_smp >= 0.1f)
				{
					float e = M1_Spd_rpm - GT_SPD_RPM;
					t_smp -= 0.1f;
					esum += e;  n++;
					if (fabsf(e) <= GT_SILKY_TOL) n_ok++;
					if (M1_Spd_rpm < mn) mn = M1_Spd_rpm;
					if (M1_Spd_rpm > mx) mx = M1_Spd_rpm;
				}
				if (t_ph >= GT_SILKY_WIN_S) stop = 1;
			}
		}
		ki_good = ki_try;      /* 整窗跑完没飞转: 记为回退安全值 */

		{
			float frac = (n > 0) ? (float)n_ok / (float)n : 0.0f;
			float mE   = (n > 0) ? esum / (float)n : -999.0f;
			const char *act;
			if (n == 0) { mn = mx = M1_Spd_rpm; }   /* WASH期断: 无样本, 极值占位 */
			if (!stall && frac >= GT_SILKY_FRAC)
			{   *p_ki = ki_try; act = "PASS"; }
			else if (mE >= 0.0f)
			{   /* 过速/摆动出带: 升Ki只会更糟, 保持交阶段3精调 */
				*p_ki = ki_try; act = "STOP(over/wobble) -> p3";
			}
			else if (ki_try >= GT_KI_MAX)
			{   /* 顶格仍欠速: FF/摩擦失配嫌疑, 交阶段3判读 */
				*p_ki = ki_try; act = "CAPPED(under) -> p3";
			}
			else
			{
				next = ki_try * GT_SILKY_MULT;
				if (next > GT_KI_MAX) next = GT_KI_MAX;
	len = sprintf(gt_vline, "# gt: silky%d Ki=%.4f in=%d/%d mE=%+.2f [%.1f..%.1f]%s RAISE -> %.4f\n",
	              try_i, (double)ki_try, n_ok, n, (double)mE, (double)mn, (double)mx,
	              stall ? " (stall)" : "", (double)next);
	Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
				ki_try = next;
				continue;
			}
	len = sprintf(gt_vline, "# gt: silky%d Ki=%.4f in=%d/%d mE=%+.2f [%.1f..%.1f]%s %s\n",
	              try_i, (double)ki_try, n_ok, n, (double)mE, (double)mn, (double)mx,
	              stall ? " (stall)" : "", act);
	Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
			return;
		}
	}
	M1_SPD_PI.Ki = ki_good;   /* 轮数用尽: 回退最后实测值(防御路径, 正常顶格先退) */
	*p_ki = ki_good;
	len = sprintf(gt_vline, "# gt: silky MAXTRY -- keep last tested Ki=%.4f\n",
	              (double)ki_good);
	Serial_SendFrameBuf((uint8_t *)gt_vline, (uint16_t)len);
}

/* gt主循环服务: 消费M1_Gain_Tune_Req, 阻塞~3-9min, 末尾入库+恢复态 */
void GainTune_Service(void)
{
	static char line[160];
	float kp0, ki0, kp = GT_KP_START, ki = 0.0f, turns;
	int len, tries;
	uint8_t st, ok_kp = 0, ok_ki = 0;

	if (!M1_Gain_Tune_Req) return;
	M1_Gain_Tune_Req = 0;
	gt_rx0 = Serial_RX_Lines;      /* 12-14: 中止判定基准('gt'命令行自身在此前已计入) */
	gt_kp_margin_done = 0;         /* 阶段3试探ADOPT标志复位(12-14八修) */

	if (M1_DRV_Fault)
	{
		Serial_SendFrame("# gt: ABORT drv-fault\n");
		return;
	}
	if (M1_Fric_En)
	{
		Serial_SendFrame("# gt: ABORT send 'F0' first (kick breaks stalls, masks the Kp test)\n");
		return;
	}

	kp0 = M1_SPD_PI.Kp; ki0 = M1_SPD_PI.Ki;   /* 失败恢复入口前值 */
#if GT_KI_CALC
	len = sprintf(line, "# gt: start tgt=%.0frpm FF=%.3f dir=%+d : zero-cal %.0fV, Kp %.3f-%.2f (Iq cap %.1fA), Ki=Kp*%.1f+silky\n",
	              (double)GT_SPD_RPM, (double)M1_SPD_FF, M1_DIR, (double)GT_ZERO_UQ,
	              (double)GT_KP_START, (double)GT_KP_MAX, (double)IQ_LIMIT_BENCH,
	              (double)GT_KI_KP_RATIO);
#else
	len = sprintf(line, "# gt: start tgt=%.0frpm FF=%.3f dir=%+d : zero-cal %.0fV, Kp %.3f-%.2f (Iq cap %.1fA), Ki live-sweep+silky\n",
	              (double)GT_SPD_RPM, (double)M1_SPD_FF, M1_DIR, (double)GT_ZERO_UQ,
	              (double)GT_KP_START, (double)GT_KP_MAX, (double)IQ_LIMIT_BENCH);
#endif
	Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
	gt_brake(GS_BRAKE_MS + 100);   /* 入场先停稳(可能带着V命令在转) */

	/* ---- 阶段0: 电零位三点校准(Check_Sensor v3, 电机步进~4s) ----
	   就地重测M1_zero_elc_Angle, 阶段1起全用新零位; 末尾随增益一起入库。
	   对齐电压=GT_ZERO_UQ(11-28五修回5V: 四修8V在母线22V/填写15.4失配下实际
	   ≈11.4V→2A过流失步, ests=-85/-6/-126互差~120°校准废; 带不动的真根因
	   =物理母线偏低, 用户已修: 电源22V+FOC_Init同步22V, 5V≈0.9A回历史工况)。
	   ests可信门(12-12): 三点环形互差>GT_ZERO_SPREAD_MAX=转子没跟上命令(拖不动/
	   失步), zero是废值——废零位下Kp爬到中段会正反馈飞转(12-12台架实锤:
	   ests=31/150/-92→4档0.4圈STALL→第5档飞转), "照跑靠Kp全STALL拦截"旧假设
	   作废, 此处直接ABORT不入库 */
	{
		int zlen = sprintf(line, "# gt: zero calibrating %.0fV, motor steps (~4s)\n",
		                   (double)GT_ZERO_UQ);
		Serial_SendFrameBuf((uint8_t *)line, (uint16_t)zlen);
	}
	if (Check_Sensor_Uq(GT_ZERO_UQ) > GT_ZERO_SPREAD_MAX)
	{
		gt_brake(GS_BRAKE_MS + 100);
		gt_arm(kp0, ki0);
		M1_Spd_rpm = 0.0f;
		Serial_SendFrame("# gt: ABORT zero-cal not credible (ests spread>10deg, rotor did not follow) -- check bus voltage/friction, nothing saved\n");
		return;
	}
	if (gt_user_abort()) goto user_abort;   /* 12-14: 零位校准期间来了串口行 */

	/* ---- 阶段1: Kp (Ki=0, ×1.35阶梯, 圈数不停; 每档从静止) ---- */
	for (tries = 0; tries < GT_TRIES_MAX; tries++)
	{
		gt_arm(kp, 0.0f);
		st = gt_run_kp(&turns);
		len = sprintf(line, "# gt: Kp=%.4f -> %.1f turns %s\n",
		              (double)kp, (double)turns,
		              (st == GT_RUN_OK) ? "PASS" : (st == GT_RUN_STALL) ? "STALL" :
		              (st == GT_RUN_RUNAWAY) ? "RUNAWAY" :
		              (st == GT_RUN_ABORT) ? "ABORT" :
		              (st == GT_RUN_SLOW) ? "SLOW" : "TIMEOUT");
		Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
		if (st == GT_RUN_ABORT) goto user_abort;     /* 12-14: 用户中止, 不入库 */
		if (st == GT_RUN_OK) { ok_kp = 1; break; }   /* 不刹车: 旋着交棒阶段2 */
		gt_brake(GS_BRAKE_MS);                        /* 失败档: 制动回静止再试下档 */
		if (st == GT_RUN_RUNAWAY)
		{   /* 飞转/倒转=零位/方向级错误: 升Kp无意义, 整段ABORT(12-12) */
			gt_arm(kp0, ki0);
			M1_Spd_rpm = 0.0f;
			Serial_SendFrame("# gt: ABORT runaway -- zero/DIR wrong (see ests line), nothing saved\n");
			return;
		}
		kp *= GT_KP_MULT;
		if (kp > GT_KP_MAX) break;
	}
	if (!ok_kp)
	{
		gt_brake(GS_BRAKE_MS);          /* 收尾制动+恢复入口前PI值, 不入库 */
		gt_arm(kp0, ki0);
		M1_Spd_rpm = 0.0f;
		Serial_SendFrame("# gt: FAIL no Kp passed 5 turns -- check zero/DIR/mechanics (top steps already at ~1.4A Iq ceiling)\n");
		return;
	}

	/* ---- 阶段2: Ki ---- */
#if GT_KI_CALC
	/* 12-12五修: Kp定案后直算跳过扫描(用户定案先试)。旋着交棒: 活设Ki不清
	   积分——阶段1期间Ki=0 integ恒0, 直算设上后integ从欠速err爬升, 阶段3
	   WASH 3s≈9×Ti冲刷到达平衡; 算偏由体检门拦+精调(×1.3/×0.7)收敛 */
	ki = kp * GT_KI_KP_RATIO;
	if (ki > GT_KI_MAX) ki = GT_KI_MAX;
	if (ki < GT_KI_MIN) ki = GT_KI_MIN;
	M1_SPD_PI.Ki = ki;
	ok_ki = 1;
	len = sprintf(line, "# gt: Ki calc Kp*%.1f = %.4f (skip sweep, silky raise next)\n",
	              (double)GT_KI_KP_RATIO, (double)ki);
	Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
	gt_silky_raise(&ki);   /* 12-14六修: 丝滑门Ki递升(欠速型×2直到带内占比≥90%) */
#else
	ok_ki = gt_ki_sweep(&ki);
#endif
	if (gt_user_abort()) goto user_abort;   /* 12-14: 丝滑/扫描期间来了串口行 */
	/* ---- 阶段3: 阶跃体检+保守精调+Kp边际试探(旋着交棒, 2026-11-30) ----
	   就地更新kp/ki; 失败/中止内部已回退好值, 照常走下方入库路径 */
	if (ok_ki)
		gt_phase3(&kp, &ki);
	gt_brake(GS_BRAKE_MS + 100);       /* 无论成败: 制动到静止(入库前置) */
	M1_Spd_rpm = 0.0f;

	if (ok_ki)
	{
		/* 收尾余量(12-14八修, 用户定案"整定完Kp/Ki都加点值"): 判据找的是最小可用值,
		   运行要裕量。Kp×1.35=一档台阶("过圈后停滞"史实, 本机P阻尼是黏滑摆短板);
		   Ki×1.2保守(Ki过高正是摆动驱动不加满); Kp若已被阶段3试探ADOPT过同倍率则
		   跳过免双重放大; 顶格GT_KP_MAX/GT_KI_MAX封顶 */
		if (!gt_kp_margin_done && kp < GT_KP_MAX)
		{
			kp *= GT_MARGIN_KP_MULT;
			if (kp > GT_KP_MAX) kp = GT_KP_MAX;
		}
		if (ki < GT_KI_MAX)
		{
			ki *= GT_MARGIN_KI_MULT;
			if (ki > GT_KI_MAX) ki = GT_KI_MAX;
		}
	len = sprintf(line, "# gt: margin Kp*%.2f%s Ki*%.2f -> Kp=%.4f Ki=%.4f\n",
	              (double)GT_MARGIN_KP_MULT, gt_kp_margin_done ? "(probe已加,skip)" : "",
	              (double)GT_MARGIN_KI_MULT, (double)kp, (double)ki);
	Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
		/* 入库: Kp/Ki/FF+电零位活值; gt_arm清积分器, MODE3斜坡从0重爬 */
		if (GainStore_Write(kp, ki, M1_SPD_FF, gs_zero_deg()))
			len = sprintf(line, "# gt: SAVED Kp=%.4f Ki=%.4f FF=%.3f zero=%.1fdeg (boot reads this)\n",
			              (double)kp, (double)ki, (double)M1_SPD_FF, (double)gs_zero_deg());
		else
			len = sprintf(line, "# gt: FLASH FAIL (Kp=%.4f Ki=%.4f live in RAM) -- retry 'gs'\n",
			              (double)kp, (double)ki);
		Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
		gt_arm(kp, ki);                 /* PI增益=整定值, 清积分器 */
	}
	else
	{
		gt_arm(kp0, ki0);               /* 恢复入口前值 */
		len = sprintf(line, "# gt: FAIL Ki -- Kp=%.4f found, last Ki=%.4f; always FAILlo/LOCK = FF short of friction, always FAILhi = check mechanics\n",
		              (double)kp, (double)ki);
		Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
	}
	return;

user_abort:   /* 12-14: 用户中止统一出口——制动+恢复入口PI+清再入队请求, 不入库 */
	gt_brake(GS_BRAKE_MS + 100);
	gt_arm(kp0, ki0);
	M1_Spd_rpm = 0.0f;
	M1_Gain_Tune_Req = 0;          /* 中止用的那行若恰是再发的gt: 不清=中止完立刻重启死循环 */
	Serial_SendFrame("# gt: ABORT user (any serial line during run), nothing saved\n");
}
