/**
 * @file    gainstore.c
 * @brief   速度环增益(Kp/Ki/FF)+电零位Flash存储实现(2026-11-27), 设计要点见gainstore.h
 *          含'gt'自动整定服务: 用户手调规程程序化(Kp=Ki=0起步→Kp扫5圈不停→Ki连续活调)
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
#include <stdio.h>
#include <math.h>

#define PI 3.14159265359f

extern float M1_SPD_FF;                /* 摩擦前馈常数A, 定义在main.c(DFOC.c:49同款extern) */
extern float M1_ZERO_CONST;           /* 电零位常数度, 定义在main.c; FOC_Init内>0=跳三点校准直用 */
extern float M1_zero_elc_Angle;       /* M1零电角度rad(上电校准或CONST换算的活值), 定义在DFOC.c:27 */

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
	Serial_SendBuf((uint8_t *)line, (uint16_t)len);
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
		Serial_SendBuf((uint8_t *)line, (uint16_t)len);
		return;
	}

	if (M1_DRV_Fault)
	{
		Serial_SendString((char *)"# gs/gc: ABORT drv-fault\n");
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

	Serial_SendBuf((uint8_t *)line, (uint16_t)len);
}

/* ============ 自动整定("gt"命令, 2026-11-27; 11-27晚三修) ============
   一条命令重装全流程: 电零位三点校准+Kp/Ki整定+全部入库, 开机直读Flash。
   阶段0 零位: Check_Sensor v3三点对齐(0/120/240°各1.2s保持, 电机步进~4s),
     对齐电压=GT_ZERO_UQ(11-28五修回5V: 四修8V在母线22V/填写15.4失配下实际
     ≈11.4V→2A过流失步, ests全乱; 带不动真根因=物理母线偏低, 已修22V+同步)。
     重测M1_zero_elc_Angle——重装动过磁铁/编码器后零位作废, 本命令就地重标,
     不再需要'gc清记录+烧CONST=0版重校'的旧流程(旧流程已废)。
   阶段1 Kp: 用户手调规程程序化(定案见记忆hand-tune-pid-procedure):
   阶段1 Kp: Kp=Ki=0起步, Kp×1.35阶梯递增, 每档从静止爬坡到工作转速,
     判据=正向净走5整圈(20480count)期间无停滞(|rpm|<1持续200ms=kick锁死判据)。
     5圈而非单圈: 11-27实测现值Kp0.03能稳转一圈数圈后停滞--单圈会放行坏Kp(用户定案5圈)。
   阶段2 Ki(11-27晚二修, 连续活调): 阶段1过档后不停机旋着交棒, Ki在运行中
     直接换(同手调姿势, 免"每档制动重启=反复采起步暂态"), 每档洗牌期
     (首档10s/档间8s, Ki换后integ重建)才按CSV节拍(12.5Hz=80ms)采10个
     M1_Spd_rpm, 判据=cnt∈[4,6](用户"10个数≈5个≥目标", 等于或超过都算)。
     !!散布只打印不设门: 一版自加的"极差≤5rpm"门在5rpm黏滑下10样本极差
     恒10~22rpm, 全档被拒+二分被困死在Ki~0.004(真实区在0.1+量级)直接FAIL,
     用户规程本无此判据, 人眼分收敛/摆由打印的样本序列自证, 已删!!
     cnt<4或停滞=升Ki(×2, 有上界括号则几何二分); cnt>6=过冲降Ki。
   基线: M1_Fric_En必须=0(kick会替Kp破摩=掩蔽停滞判据, F0回退对照态), FF用
   当前RAM值(Kp只需扛FF盖不住的残余, 存库的Kp-FF对自洽), 只正向。
   配套: 11-27晚PI的"条件积分冻结"试验已回退为原钳位累积(冻结在超速侧不
   退绕把平衡点锁死在目标上方, 台架5rpm实测锁16rpm), 二修期间整定的数据作废。
   末尾GainStore_Write连阶段0新校的零位(度)一起入库, 下次开机直读免编译。
   Kp失败恢复入口前PI值不入库; Ki失败同样恢复但打印找到的Kp供手调。
   期限: 整段阻塞~3-7min(Kp每败档~5s快败/过档~40-90s(10rpm下爬坡6.3s+5圈30s起)
   +Ki约8档×~9s), zp同款"ISR置标志+主循环消费", 试跑循环节拍=TIM2_Flag(与fi/主环同源)。 */
#define GT_SPD_RPM        10.0f    /* 整定目标=工作转速(11-28 5->10rpm): 破摩Kp门槛=(静摩-FF)/此值,
                                      err翻倍→门槛减半, 起点/起步窗/钳位点评注联动改 */
#define GT_ZERO_UQ        5.0f     /* 阶段0对齐电压V(11-28五修回5V): 四修8V台架翻车——母线实为22V而
                                      voltage_power_supply填15.4(失配×1.43), 8V命令实际≈11.4V→2A超
                                      采样量程±1.65A→电流削顶转子失步, ests=-85/-6/-126互差~120°校准废。
                                      带不动的真根因=物理母线偏低(用户实测发现), 已修: 电源22V+
                                      FOC_Init同步22V; 5V≈0.9A与11-16~11-27历史校准定案工况一致 */
#define GT_SLEW_RPS       1.58f    /* 目标斜坡rpm/s(=MODE3 SPD_SLEW 5.33e-4/tick×2.96kHz) */
#define GT_TURNS          5        /* Kp判据圈数(用户定案) */
#define GT_TURNS_CNT      (GT_TURNS * 4096)
#define GT_ARM_S          7.5f     /* 起步窗口(11-28随10rpm联动4->7.5): 爬坡10/1.58=6.3s+破摩余量,
                                      之后才判停滞(初段扭矩在建, 误判停滞会杀好Kp) */
#define GT_STALL_RPM      1.0f     /* 停滞=|转速|<此值(kick锁死判据同款) */
#define GT_STALL_S        0.2f     /* 持续200ms=停滞 */
#define GT_KP_TMO_S       120.0f   /* 5圈超时: 10rpm理想30s, P欠速(爬得慢)放宽4倍 */
#define GT_KP_START       0.003f   /* 阶梯起点(11-28随10rpm联动0.006->0.003): 门槛≈(静摩0.19-FF0.13)/
                                      err10rpm≈0.006, 从其下半档起 */
#define GT_KP_MULT        1.35f
#define GT_KP_MAX         1.0f     /* 封顶=Flash护栏GS_KP_MAX(11-28四修0.3->1.0, 重装摩擦大留高档位)。
                                      !!err=10rpm下Kp≥(Iq限幅1.5-FF0.13)/10≈0.14后输出已钳位, 0.14~1.0
                                      档实际同力(多扫的只是饱和区), 加力的真杠杆=IQ_LIMIT_BENCH(1.2->1.5)!! */
#define GT_KI_START       0.005f   /* ×2阶梯: 0.005->0.01->0.02->0.04->0.08->0.16->0.32->0.5
                                      覆盖用户手调的0.1+量级(一版0.002×1.5+二分被困低位=FAIL教训) */
#define GT_KI_MULT        2.0f
#define GT_KI_MAX         0.5f     /* =Flash护栏GS_KI_MAX(11-28四修0.3->0.5) */
#define GT_KI_MIN         1e-4f
#define GT_WASH_FIRST_S   10.0f    /* 首档洗牌: 阶段2起步+首个Ki生效后的暂态冲刷窗 */
#define GT_WASH_S         8.0f     /* 档间洗牌: 活换Ki后integ重建窗 */
#define GT_SWEEP_TMO_S    240.0f   /* 阶段2总超时 */
#define GT_SAMPLE_N       10
#define GT_SAMPLE_ITV_S   0.08f    /* CSV节拍12.5Hz(2026-10-22超时实测标定) */
#define GT_CNT_LO         4        /* 达标计数窗[4,6]=用户"5个左右≥目标" */
#define GT_CNT_HI         6
#define GT_TRIES_MAX      20      /* Kp阶梯0.003×1.35^19≈0.90触顶需20档(11-28随起点联动, 恰满配额;
                                      0.14后早已同力, 0.90与1.0封顶无物理差别) */

/* 试跑结局 */
#define GT_RUN_OK         0        /* Kp档=5圈完成 */
#define GT_RUN_STALL      1
#define GT_RUN_TMO        2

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
		if (prog >= GT_TURNS_CNT) { status = GT_RUN_OK; break; }
		if (gt_t >= GT_KP_TMO_S)  { status = GT_RUN_TMO; break; }
	}
	if (turns) *turns = (float)prog / 4096.0f;
	return status;
}

/* 阶段2: Ki连续活调(不停机换Ki)。每档: 活设Ki(不清积分, 同手调姿势, 洗牌期
   integ自重建)->洗牌->采10样本->cnt三分类。返回1=成功(*p_ki), 0=失败(*p_ki=末试值) */
static uint8_t gt_ki_sweep(float *p_ki)
{
	static char line[160];
	static float smp[GT_SAMPLE_N];
	float ki = GT_KI_START, ki_lo = 0.0f, ki_hi = 0.0f, next;
	float dt, stall_t = 0.0f, samp_t = 0.0f, t_seg = 0.0f, wash_s;
	float vmin, vmax, spread;
	int i, n_smp = 0, n_ok, len, seg;
	uint8_t in_sample, stall_hit;

	gt_t = 0.0f;                    /* 阶段2时钟重置: 打印t列=采样时刻可查 */
	gt_ramped = GT_SPD_RPM;         /* 旋着交棒: 斜坡目标直接=工作转速 */

	for (seg = 0; seg < GT_TRIES_MAX; seg++)
	{
		M1_SPD_PI.Ki = ki;          /* 活调: 不清积分, 洗牌期让integ重建 */
		t_seg = 0.0f; stall_t = 0.0f; samp_t = 0.0f;
		n_smp = 0; in_sample = 0; stall_hit = 0;
		wash_s = (seg == 0) ? GT_WASH_FIRST_S : GT_WASH_S;

		while (1)
		{
			if (!gt_tick(&dt)) continue;
			t_seg += dt;

			/* 停滞监测(全程): ≥200ms静止=该档失败信号; 不abort运行(P+FF会再
			   破摩接着跑, 升Ki重试) */
			if (fabsf(M1_Spd_rpm) < GT_STALL_RPM) stall_t += dt;
			else stall_t = 0.0f;
			if (stall_t >= GT_STALL_S) stall_hit = 1;

			if (!in_sample)
			{
				if (t_seg >= wash_s) { in_sample = 1; samp_t = 0.0f; }
			}
			else
			{
				samp_t += dt;
				if (samp_t >= GT_SAMPLE_ITV_S)
				{
					samp_t = 0.0f;
					smp[n_smp] = M1_Spd_rpm;
					if (++n_smp >= GT_SAMPLE_N) break;
				}
			}
			if (gt_t >= GT_SWEEP_TMO_S) break;   /* 总超时: 按已采样本处置 */
		}

		n_ok = 0; vmin = vmax = smp[0];
		for (i = 0; i < n_smp; i++)
		{
			if (smp[i] >= GT_SPD_RPM) n_ok++;      /* 等于或超过目标都算达标 */
			if (smp[i] < vmin) vmin = smp[i];
			if (smp[i] > vmax) vmax = smp[i];
		}
		spread = vmax - vmin;
		len = sprintf(line, "# gt: Ki=%.4f t=%.0fs cnt=%d/10 spr=%.1f |",
		              (double)ki, (double)gt_t, n_ok, (double)spread);
		for (i = 0; i < n_smp && len < 128; i++)
			len += sprintf(line + len, " %.1f", (double)smp[i]);
		len += sprintf(line + len, "%s%s\n",
		               stall_hit ? " (stall)" : "",
		               (n_smp < GT_SAMPLE_N) ? " (tmo)" : "");
		Serial_SendBuf((uint8_t *)line, (uint16_t)len);

		if (n_smp < GT_SAMPLE_N) { *p_ki = ki; return 0; }  /* 总超时: 样本不满, 撤 */

		if (!stall_hit && n_ok >= GT_CNT_LO && n_ok <= GT_CNT_HI)
		{ *p_ki = ki; return 1; }                            /* ≈5/10达标: 收工 */

		if (n_ok < GT_CNT_LO || stall_hit)
		{   /* 欠速/停摆: 升Ki */
			if (ki >= GT_KI_MAX) { *p_ki = ki; return 0; }  /* 顶格仍欠: FF/摩擦失配 */
			ki_lo = ki;
			next = (ki_hi > 0.0f) ? sqrtf(ki_lo * ki_hi) : ki * GT_KI_MULT;
			if (next > GT_KI_MAX) next = GT_KI_MAX;
		}
		else
		{   /* 过冲(cnt>6): 降Ki */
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

/* gt主循环服务: 消费M1_Gain_Tune_Req, 阻塞~3-8min, 末尾入库+恢复态 */
void GainTune_Service(void)
{
	static char line[160];
	float kp0, ki0, kp = GT_KP_START, ki = 0.0f, turns;
	int len, tries;
	uint8_t st, ok_kp = 0, ok_ki = 0;

	if (!M1_Gain_Tune_Req) return;
	M1_Gain_Tune_Req = 0;

	if (M1_DRV_Fault)
	{
		Serial_SendString((char *)"# gt: ABORT drv-fault\n");
		return;
	}
	if (M1_Fric_En)
	{
		Serial_SendString((char *)"# gt: ABORT send 'F0' first (kick breaks stalls, masks the Kp test)\n");
		return;
	}

	kp0 = M1_SPD_PI.Kp; ki0 = M1_SPD_PI.Ki;   /* 失败恢复入口前值 */
	len = sprintf(line, "# gt: start tgt=%.0frpm FF=%.3f dir=+ : zero-cal %.0fV, Kp %.3f-%.2f (Iq cap %.1fA), Ki live-sweep\n",
	              (double)GT_SPD_RPM, (double)M1_SPD_FF, (double)GT_ZERO_UQ,
	              (double)GT_KP_START, (double)GT_KP_MAX, (double)IQ_LIMIT_BENCH);
	Serial_SendBuf((uint8_t *)line, (uint16_t)len);
	gt_brake(GS_BRAKE_MS + 100);   /* 入场先停稳(可能带着V命令在转) */

	/* ---- 阶段0: 电零位三点校准(Check_Sensor v3, 电机步进~4s) ----
	   就地重测M1_zero_elc_Angle, 阶段1起全用新零位; 末尾随增益一起入库。
	   对齐电压=GT_ZERO_UQ(11-28五修回5V: 四修8V在母线22V/填写15.4失配下实际
	   ≈11.4V→2A过流失步, ests=-85/-6/-126互差~120°校准废; 带不动的真根因
	   =物理母线偏低, 用户已修: 电源22V+FOC_Init同步22V, 5V≈0.9A回历史工况)。
	   ests三点互差>10°=校准不可信(磁铁/编码器问题)——照跑, Kp阶段会全STALL
	   自然拦截并提示(不在此重复设门) */
	{
		int zlen = sprintf(line, "# gt: zero calibrating %.0fV, motor steps (~4s)\n",
		                   (double)GT_ZERO_UQ);
		Serial_SendBuf((uint8_t *)line, (uint16_t)zlen);
	}
	Check_Sensor_Uq(GT_ZERO_UQ);

	/* ---- 阶段1: Kp (Ki=0, ×1.35阶梯, 5圈不停; 每档从静止) ---- */
	for (tries = 0; tries < GT_TRIES_MAX; tries++)
	{
		gt_arm(kp, 0.0f);
		st = gt_run_kp(&turns);
		len = sprintf(line, "# gt: Kp=%.4f -> %.1f turns %s\n",
		              (double)kp, (double)turns,
		              (st == GT_RUN_OK) ? "PASS" : (st == GT_RUN_STALL) ? "STALL" : "TIMEOUT");
		Serial_SendBuf((uint8_t *)line, (uint16_t)len);
		if (st == GT_RUN_OK) { ok_kp = 1; break; }   /* 不刹车: 旋着交棒阶段2 */
		gt_brake(GS_BRAKE_MS);                        /* 失败档: 制动回静止再试下档 */
		kp *= GT_KP_MULT;
		if (kp > GT_KP_MAX) break;
	}
	if (!ok_kp)
	{
		gt_brake(GS_BRAKE_MS);          /* 收尾制动+恢复入口前PI值, 不入库 */
		gt_arm(kp0, ki0);
		M1_Spd_rpm = 0.0f;
		Serial_SendString((char *)"# gt: FAIL no Kp passed 5 turns -- check zero/DIR/mechanics (top steps already at ~1.4A Iq ceiling)\n");
		return;
	}

	/* ---- 阶段2: Ki 连续活调(旋着交棒, 不停机) ---- */
	ok_ki = gt_ki_sweep(&ki);
	gt_brake(GS_BRAKE_MS + 100);       /* 无论成败: 制动到静止(入库前置) */
	M1_Spd_rpm = 0.0f;

	if (ok_ki)
	{
		/* 入库: Kp/Ki/FF+电零位活值; gt_arm清积分器, MODE3斜坡从0重爬 */
		if (GainStore_Write(kp, ki, M1_SPD_FF, gs_zero_deg()))
			len = sprintf(line, "# gt: SAVED Kp=%.4f Ki=%.4f FF=%.3f zero=%.1fdeg (boot reads this)\n",
			              (double)kp, (double)ki, (double)M1_SPD_FF, (double)gs_zero_deg());
		else
			len = sprintf(line, "# gt: FLASH FAIL (Kp=%.4f Ki=%.4f live in RAM) -- retry 'gs'\n",
			              (double)kp, (double)ki);
		Serial_SendBuf((uint8_t *)line, (uint16_t)len);
		gt_arm(kp, ki);                 /* PI增益=整定值, 清积分器 */
	}
	else
	{
		gt_arm(kp0, ki0);               /* 恢复入口前值 */
		len = sprintf(line, "# gt: FAIL Ki -- Kp=%.4f found, last Ki=%.4f; cnt always<4 = FF short of friction, cnt always>6 = check mechanics\n",
		              (double)kp, (double)ki);
		Serial_SendBuf((uint8_t *)line, (uint16_t)len);
	}
}
