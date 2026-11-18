/**
 * @file    zerostore.c
 * @brief   M1零电角度Flash存储实现(2026-11-18), 设计要点见zerostore.h
 *
 * 擦写时机铁律(为什么只在任务上下文/校准结尾调本模块):
 *   F1页擦除典型20~40ms期间, 取指总线停摆——CPU冻在flash读上, 中断只延迟不丢,
 *   但PWM输出冻结在最后写入的CCR。所以写Flash前调用方必须先把三相归零矢量
 *   (CCR=0), 冻结在0=下管全开, 电机无激励, 绝不能在PWM带载运行/中断里擦写。
 *
 * 断电安全: 写入只发生在校准通过且PWM已关的瞬间; 若擦/写中途掉电, 最坏结果=
 * 记录残缺 → 下次开机CRC不过 → 自动回退v3校准(与"从未写过"同路径), 不会带伤运行。
 */

#include "zerostore.h"
#include "stm32f10x_flash.h"
#include "pwm.h"
#include "Serial.h"
#include <stdio.h>

/* CRC16-CCITT(查表免了, 12字节×8位移位开销可忽略): 多项式0x1021, 初值0xFFFF */
static uint16_t ZS_Crc16(const uint8_t *p, uint16_t n)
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
uint8_t ZeroStore_Read(struct ZeroRec *out)
{
	const uint8_t *p = (const uint8_t *)ZS_PAGE_ADDR;
	uint32_t magic = (uint32_t)p[0] | ((uint32_t)p[1] << 8)
	               | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);

	if (magic != ZS_MAGIC) return 0;          /* 擦后全0xFF/从未写入/魔术不符 */

	out->magic      = magic;
	out->ver        = (uint16_t)(p[4] | ((uint16_t)p[5] << 8));
	out->zero_d10   = (uint16_t)(p[6] | ((uint16_t)p[7] << 8));
	out->spread_d10 = (uint16_t)(p[8] | ((uint16_t)p[9] << 8));
	out->boots      = (uint16_t)(p[10] | ((uint16_t)p[11] << 8));
	out->crc        = (uint16_t)(p[12] | ((uint16_t)p[13] << 8));
	out->rsvd       = (uint16_t)(p[14] | ((uint16_t)p[15] << 8));

	if (out->ver != ZS_VER)          return 0; /* 旧版布局: 判废走重校 */
	if (out->zero_d10 > 3600)        return 0; /* 量程护栏(0~360.0°) */
	if (ZS_Crc16(p, 12) != out->crc) return 0; /* 残缺/位翻转: 判废走重校 */
	return 1;
}

/* 擦页+编程16字节+读回验证。调用前提: PWM已归零矢量。返回1=验证通过 */
uint8_t ZeroStore_Write(float zero_deg, float spread_deg)
{
	struct ZeroRec old;
	uint16_t w[8];                            /* 8个半字=16字节 */
	uint8_t  b[16];
	uint8_t  i;

	/* 入库次数续累计(旧记录CRC不过也照样+1, boots只是寿命观测不是数据) */
	if (!ZeroStore_Read(&old)) old.boots = 0;

	{
		uint32_t z   = (uint32_t)(zero_deg   * 10.0f + 0.5f);   /* 四舍五入到0.1° */
		uint32_t sp  = (uint32_t)(spread_deg * 10.0f + 0.5f);
		if (z > 3600) z = 3600;
		if (sp > 6000) sp = 6000;             /* 护栏: 离散度上限60°封顶 */

		b[0] = (uint8_t)(ZS_MAGIC);        b[1] = (uint8_t)(ZS_MAGIC >> 8);
		b[2] = (uint8_t)(ZS_MAGIC >> 16);  b[3] = (uint8_t)(ZS_MAGIC >> 24);
		b[4] = (uint8_t)(ZS_VER);          b[5] = 0;
		b[6] = (uint8_t)z;                 b[7] = (uint8_t)(z >> 8);
		b[8] = (uint8_t)sp;                b[9] = (uint8_t)(sp >> 8);
		b[10] = (uint8_t)(old.boots + 1);  b[11] = (uint8_t)((old.boots + 1) >> 8);
		/* b[12..13]=CRC(算完回填), b[14..15]=0xFFFF */
		b[14] = 0xFF; b[15] = 0xFF;
		{
			uint16_t crc = ZS_Crc16(b, 12);
			b[12] = (uint8_t)crc; b[13] = (uint8_t)(crc >> 8);
		}
		for (i = 0; i < 8; i++)
			w[i] = (uint16_t)(b[2 * i] | ((uint16_t)b[2 * i + 1] << 8));
	}

	/* 标准FPEC序列: 解锁→清标志→页擦除→半字编程→上锁(库函数内部自等BSY) */
	FLASH_Unlock();
	FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
	if (FLASH_ErasePage(ZS_PAGE_ADDR) != FLASH_COMPLETE) { FLASH_Lock(); return 0; }
	for (i = 0; i < 8; i++)
	{
		if (FLASH_ProgramHalfWord(ZS_PAGE_ADDR + (uint32_t)i * 2, w[i]) != FLASH_COMPLETE)
		{
			FLASH_Lock();
			return 0;
		}
	}
	FLASH_Lock();

	/* 读回验证: 逐半字比对(等价于重走一遍拼装+CRC, 更直接) */
	for (i = 0; i < 8; i++)
	{
		uint16_t rb = *(volatile uint16_t *)(ZS_PAGE_ADDR + (uint32_t)i * 2);
		if (rb != w[i]) return 0;
	}
	return 1;
}

/* ============ 测试板Flash验证钩子(2026-11-18), 用法见zerostore.h ============ */

/* 整页擦除回0xFF(调试用) */
uint8_t ZeroStore_ErasePage(void)
{
	FLASH_Unlock();
	FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
	if (FLASH_ErasePage(ZS_PAGE_ADDR) != FLASH_COMPLETE) { FLASH_Lock(); return 0; }
	FLASH_Lock();
	return 1;
}

volatile uint8_t ZS_Dbg_Req = 0;   /* 调试器写: 1=写测试记录 2=擦页; 本服务消费后清0 */

/* 主循环周期调用: ZS_Dbg_Req置1/2时做一次手动Flash擦/写(串口同步回显结果)。
   擦写前三相CCR归零(同ZeroStore_Write调用前提: 擦页取指停摆20~40ms, 冻零矢量) */
void ZeroStore_Debug_Service(void)
{
	static char dline[48];
	int len;
	if (!ZS_Dbg_Req) return;

	M1_PWM_A(0); M1_PWM_B(0); M1_PWM_C(0);

	if (ZS_Dbg_Req == 1)
	{
		uint8_t ok = ZeroStore_Write(123.4f, 5.6f);   /* 固定测试值: Memory窗口肉眼可辨 */
		len = sprintf(dline, "# zs-dbg: %s (123.4deg/5.6deg)\n",
		              ok ? "wrote test rec" : "WRITE FAIL");
	}
	else /* 2 = 擦页 */
	{
		uint8_t ok = ZeroStore_ErasePage();
		len = sprintf(dline, "# zs-dbg: %s\n", ok ? "page erased -> 0xFF" : "ERASE FAIL");
	}
	ZS_Dbg_Req = 0;
	Serial_SendBuf((uint8_t *)dline, len);
}
