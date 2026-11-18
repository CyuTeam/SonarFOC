/**
 * @file    zerostore.h
 * @brief   M1零电角度Flash存储(2026-11-18)
 *          依据: 零偏是纯机械装配量(转子磁铁↔定子绕组A相电轴↔AS5600芯片零点三者的
 *          角度关系), 断电不丢(Flash)、跨开机不变(机械没动)——DFOC.c注: 两boot独立
 *          解出131°/125°互证<±6°即其实验证明。校准一次入库, 之后开机直读:
 *          上电不震(不再三点对齐)+零位质量一次定案(不再随每次校准质量波动)。
 *          !!重装(动过磁铁/编码器PCB/换电机)后此值作废, 串口'zc'重校一次即重新入库!!
 *
 *          存储: F103C8末页0x0800FC00(1KB, 页擦除粒度)。工程IROM已缩到0xFC00,
 *          链接器从制度上保证代码永不侵占此页(只靠"现在才17K"是碰运气);
 *          烧录器擦除方式须为"Erase Sectors"(只擦写用到的页), 末页数据才能
 *          跨烧录存活——"Erase Full Chip"会把它一起擦掉。
 */

#ifndef __ZEROSTORE_H
#define __ZEROSTORE_H

#include "stm32f10x.h"

/* 末页基地址与记录标识 */
#define ZS_PAGE_ADDR   0x0800FC00UL   /* 64K芯片末页(IROM=0xFC00后代码区之外) */
#define ZS_MAGIC       0x5A3C0F01UL    /* 记录魔术字(区分擦后全0xFF/垃圾/有效) */
#define ZS_VER         1               /* 记录格式版本(布局改动时+1, 旧版判废重校) */

/* 零位记录(16字节=8个半字, 一次页擦除内编程; 字段小端手工拼装不依赖结构体对齐) */
struct ZeroRec {
	uint32_t magic;       /* 偏移0: ZS_MAGIC */
	uint16_t ver;         /* 偏移4: ZS_VER */
	uint16_t zero_d10;    /* 偏移6: 零电角度, 0.1°分辨率, 0~3600 */
	uint16_t spread_d10;  /* 偏移8: 校准可信度=ests三点圆极差, 0.1°分辨率 */
	uint16_t boots;       /* 偏移10: 累计入库次数(寿命观测: F1额定1万次擦写) */
	uint16_t crc;         /* 偏移12: CRC16-CCITT, 覆盖前12字节 */
	uint16_t rsvd;        /* 偏移14: 保留, 编程0xFFFF凑整16字节 */
};

uint8_t ZeroStore_Read(struct ZeroRec *out);            /* 1=记录存在且magic/版本/CRC/量程全通过 */
uint8_t ZeroStore_Write(float zero_deg, float spread_deg); /* 1=擦+写+读回验证全通过 */
uint8_t ZeroStore_ErasePage(void);                      /* 整页擦除回0xFF(调试用); 1=擦除完成 */

/* ============ 测试板Flash验证钩子(2026-11-18, 调试器手动触发) ============
   动因: 单板无电机工况下单独验证"擦除→写入→断电→读出"链路, 不依赖校准。
   用法(Keil调试器, Debug页取消"Load Application at Startup"=上电不重烧不擦):
   Watch窗口把 ZS_Dbg_Req 改 1 或 2(目标运行中改需开Periodic Window Update,
   或halt→改→run), 主循环服务消费后自动清0; Memory窗口看0x0800FC00:
     1 = 写一条肉眼可辨的测试记录(123.4°/5.6°), 期望字节(boots=1时):
         01 0F 3C 5A 01 00 D2 04 38 00 01 00 DF DE FF FF
         (D2 04=0x04D2=1234→123.4°; 38 00=56→5.6°; DF DE=CRC16, boots每次写+1)
     2 = 整页擦除, 回全FF
   断电验证: 退出调试→ST-Link也断(它会给板供电!)→重上电→再进调试(不Load)
   →Memory仍是上面字节=断电不丢实锤。测完发2擦掉测试值即可。 */
extern volatile uint8_t ZS_Dbg_Req;                     /* 调试器写: 1=写测试记录 2=擦页; 固件消费后清0 */
void ZeroStore_Debug_Service(void);                     /* 主循环每周期调用, 无请求零开销 */

#endif
