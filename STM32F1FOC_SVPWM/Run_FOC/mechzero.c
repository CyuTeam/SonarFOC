/**
 * @file    mechzero.c
 * @brief   M1探头机械朝向零位Flash存储实现(2026-11-21), 设计要点见mechzero.h
 *
 * 擦写时机铁律(为什么MechZero_Write只在MechZero_Service里调):
 *   F1页擦除典型20~40ms期间, 取指总线停摆——CPU冻在flash读上, 中断只延迟不丢,
 *   但PWM输出冻结在最后写入的CCR。所以写Flash前调用方必须先把三相归零矢量
 *   (CCR=0), 冻结在0=下管全开, 电机无激励, 绝不能在PWM带载运行/中断里擦写。
 *
 * 断电安全: 写入只发生在静止校验通过且PWM已关的瞬间; 若擦/写中途掉电, 最坏结果=
 * 记录残缺 → 下次开机CRC不过 → 零位=0(与"从未标定"同路径), 不会带伤运行。
 */

#include "mechzero.h"
#include "stm32f10x_flash.h"
#include "pwm.h"        /* M1_PWM_A/B/C: 制动归零 */
#include "AS5600.h"     /* AS5600_GetRawData/M1_count: 采样 */
#include "Delay.h"      /* delay_ms(小写!纯软件空转, 不动SysTick计数模式) */
#include "Serial.h"
#include <stdio.h>

/* 运行时状态: MechZero_Init写一次, zp服务更新; 声呐ISR(Serial.c)读M1_MechZero */
volatile uint16_t M1_MechZero     = 0;   /* 0=未标定, 上报退化裸count */
volatile uint8_t  M1_MechZero_Valid = 0;
volatile uint8_t  M1_MechZero_Req = 0;   /* USART1 ISR置1, MechZero_Service消费 */

/* CRC16-CCITT(查表免了, 12字节x8位移位开销可忽略): 多项式0x1021, 初值0xFFFF */
static uint16_t MZ_Crc16(const uint8_t *p, uint16_t n)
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

/* 从末页原始字节拼出记录(小端手工解包, 不做对齐假设) + 全项校验 */
uint8_t MechZero_Read(struct MZ_Rec *out)
{
	const uint8_t *p = (const uint8_t *)MZ_PAGE_ADDR;
	uint32_t magic = (uint32_t)p[0] | ((uint32_t)p[1] << 8)
	               | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);

	if (magic != MZ_MAGIC) return 0;          /* 擦后全0xFF/从未写入/魔术不符 */

	out->magic      = magic;
	out->ver        = (uint16_t)(p[4] | ((uint16_t)p[5] << 8));
	out->zero_cnt   = (uint16_t)(p[6] | ((uint16_t)p[7] << 8));
	out->spread_cnt = (uint16_t)(p[8] | ((uint16_t)p[9] << 8));
	out->cals       = (uint16_t)(p[10] | ((uint16_t)p[11] << 8));
	out->crc        = (uint16_t)(p[12] | ((uint16_t)p[13] << 8));
	out->rsvd       = (uint16_t)(p[14] | ((uint16_t)p[15] << 8));

	if (out->ver != MZ_VER)              return 0; /* 旧版布局: 判废走未标定 */
	if (out->zero_cnt > 4095)            return 0; /* 量程护栏 */
	if (MZ_Crc16(p, 12) != out->crc)     return 0; /* 残缺/位翻转: 判废走未标定 */
	return 1;
}

/* 擦页+编程16字节+读回验证。调用前提: PWM已归零矢量。返回1=验证通过 */
uint8_t MechZero_Write(uint16_t zero_cnt, uint16_t spread_cnt)
{
	struct MZ_Rec old;
	uint16_t w[8];                            /* 8个半字=16字节 */
	uint8_t  b[16];
	uint8_t  i;
	uint16_t cals_new;

	/* 标定次数续累计(旧记录CRC不过也照样+1, cals只是寿命观测不是数据) */
	if (!MechZero_Read(&old)) old.cals = 0;
	cals_new = (uint16_t)(old.cals + 1);

	if (zero_cnt > 4095)     zero_cnt   = 0;   /* 护栏: 调用方已保证, 双保险 */
	if (spread_cnt > 4095)   spread_cnt = 4095;

	b[0] = (uint8_t)(MZ_MAGIC);         b[1] = (uint8_t)(MZ_MAGIC >> 8);
	b[2] = (uint8_t)(MZ_MAGIC >> 16);   b[3] = (uint8_t)(MZ_MAGIC >> 24);
	b[4] = (uint8_t)(MZ_VER);           b[5] = 0;
	b[6] = (uint8_t)zero_cnt;           b[7] = (uint8_t)(zero_cnt >> 8);
	b[8] = (uint8_t)spread_cnt;         b[9] = (uint8_t)(spread_cnt >> 8);
	b[10] = (uint8_t)cals_new;          b[11] = (uint8_t)(cals_new >> 8);
	/* b[12..13]=CRC(算完回填), b[14..15]=0xFFFF */
	b[14] = 0xFF; b[15] = 0xFF;
	{
		uint16_t crc = MZ_Crc16(b, 12);
		b[12] = (uint8_t)crc; b[13] = (uint8_t)(crc >> 8);
	}
	for (i = 0; i < 8; i++)
		w[i] = (uint16_t)(b[2 * i] | ((uint16_t)b[2 * i + 1] << 8));

	/* 标准FPEC序列: 解锁→清标志→页擦除→半字编程→上锁(库函数内部自等BSY) */
	FLASH_Unlock();
	FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
	if (FLASH_ErasePage(MZ_PAGE_ADDR) != FLASH_COMPLETE) { FLASH_Lock(); return 0; }
	for (i = 0; i < 8; i++)
	{
		if (FLASH_ProgramHalfWord(MZ_PAGE_ADDR + (uint32_t)i * 2, w[i]) != FLASH_COMPLETE)
		{
			FLASH_Lock();
			return 0;
		}
	}
	FLASH_Lock();

	/* 读回验证: 逐半字比对 */
	for (i = 0; i < 8; i++)
	{
		uint16_t rb = *(volatile uint16_t *)(MZ_PAGE_ADDR + (uint32_t)i * 2);
		if (rb != w[i]) return 0;
	}
	return 1;
}

/* 上电读取: 只读不擦(ms级, 任意时刻安全)。无记录→zero=0+提示标定 */
void MechZero_Init(void)
{
	struct MZ_Rec rec;
	static char line[80];    /* static: TXE中断发送跨函数返回, 栈buffer会被覆写 */
	int len;

	M1_MechZero = 0;
	M1_MechZero_Valid = 0;
	if (MechZero_Read(&rec))
	{
		M1_MechZero = rec.zero_cnt;
		M1_MechZero_Valid = 1;
		len = sprintf(line, "# mechzero: zero=%u (flash ok, cal#%u, spread=%u)\n",
		              (unsigned)rec.zero_cnt, (unsigned)rec.cals, (unsigned)rec.spread_cnt);
	}
	else
	{
		/* 无记录/损坏: 零位=0, 声呐上报退化成裸count(与旧固件逐字节兼容) */
		len = sprintf(line, "# mechzero: NO RECORD -> zero=0 (send 'zp' to calibrate)\n");
	}
	Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
}

/* zp主循环服务: 消费M1_MechZero_Req, 整段阻塞约1s(TIM2_Flag布尔无溢出, 遥测断1s无害) */
void MechZero_Service(void)
{
	static uint16_t smp[MZ_SAMPLE_N];
	static char line[80];
	int32_t dsum;
	int16_t d, dmax;
	uint16_t ref, zero, spread;
	int i, len;

	if (!M1_MechZero_Req) return;
	M1_MechZero_Req = 0;              /* 消费(执行中再收zp则下一轮重跑, 行为正确) */

	/* 1. 撤驱动: 三相CCR=0=零矢量(下管全通短路制动), 旋转中的转子快速刹停 */
	M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);

	/* 2. 制动/摆位窗口600ms: 持续读角度喂AS5600毛刺滤波(滤波器要连续喂数) */
	for (i = 0; i < MZ_COAST_MS / MZ_SAMPLE_ITV_MS; i++)
	{
		(void)AS5600_GetRawData();
		delay_ms(MZ_SAMPLE_ITV_MS);
	}

	/* 3. 静止校验+采样: 64次x5ms=320ms窗 */
	for (i = 0; i < MZ_SAMPLE_N; i++)
	{
		(void)AS5600_GetRawData();
		smp[i] = M1_count;
		delay_ms(MZ_SAMPLE_ITV_MS);
	}

	/* 4. 圆域统计(±2048回绕折算): 参考首样本, 均值+圆极差(纯整数无浮点) */
	ref = smp[0]; dsum = 0; dmax = 0;
	for (i = 0; i < MZ_SAMPLE_N; i++)
	{
		d = (int16_t)(smp[i] - ref);
		if (d > 2048)       d -= 4096;
		else if (d < -2048) d += 4096;
		dsum += d;
		if (d > dmax) dmax = d;
		if (-d > dmax) dmax = (int16_t)(-d);
	}
	zero   = (uint16_t)((ref + (dsum + MZ_SAMPLE_N / 2) / MZ_SAMPLE_N) & 0x0FFF);
	spread = (uint16_t)dmax;

	/* 5. 静止判据: 波动大=还在转/手抖, 拒绝入库不磨损Flash */
	if (dmax > MZ_STILL_THRESH)
	{
		len = sprintf(line, "# zp: REJECT moving (spread=%u) -- wait stop, resend\n",
		              (unsigned)spread);
		Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
		return;
	}

	/* 6. 写末页(三相CCR已=0, 满足擦写铁律)+读回验证 */
	if (MechZero_Write(zero, spread))
	{
		M1_MechZero = zero;
		M1_MechZero_Valid = 1;
		len = sprintf(line, "# zp: OK zero=%u spread=%u\n",
		              (unsigned)zero, (unsigned)spread);
	}
	else
	{
		M1_MechZero = zero;         /* RAM零位照样生效, 仅持久化失败 */
		M1_MechZero_Valid = 1;
		len = sprintf(line, "# zp: FLASH FAIL (zero=%u in RAM only, retry)\n",
		              (unsigned)zero);
	}
	Serial_SendFrameBuf((uint8_t *)line, (uint16_t)len);
}
