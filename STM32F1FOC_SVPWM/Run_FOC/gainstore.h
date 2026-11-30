/**
 * @file    gainstore.h
 * @brief   速度环增益(Kp/Ki/FF)+电零位Flash存储+开机直读, 含'gt'自动整定(2026-11-27)
 *
 * 动因: 滑环每次重装摩擦特性都变(2026-11-27实测: 现值Kp0.03可稳转一圈, 数圈后
 * 停滞, 且仅限本次装配), Kp/Ki须按装配重调。调好的值+电零位入Flash开机直读,
 * 覆盖main.c代码默认——重装现场标一次, 之后上电即用, 免重编译烧录。与mechzero
 * (机械零位)同构: 那边管"朝向基准档", 本模块管"整定档"。
 *
 * 页分配(页擦除是整页1KB, 两模块必须分页互不干扰):
 *   末页0x0800FC00=mechzero; 本页0x0800FB00=倒数第二页;
 *   IROM1缩到0xFB00(工程已改), 代码上限62KB(现~23.4KB, 余量充足)。
 *
 * 写入时机铁律(同mechzero): 页擦除20~40ms取指总线停摆, PWM冻结在最后CCR——
 * 必须先把三相归零矢量(冻结在0=下管全开, 电机无激励)才准擦写, 故gs/gc/gt服务
 * 先短路制动再动Flash。
 *
 * 工作流(!!调机实时改的是M1_SPD_PI.Kp/Ki结构体成员——调试器Watch直改PI,
 * main.c的M1_SPD_KP/KI只是开机种子, gs存的是PI活值!!):
 *   'gt\n' = 重装一条龙: 电零位三点校准(电机步进~4s)→Kp=Ki=0起步→Kp阶梯
 *            扫到5圈不停→Ki连续活调(不停机换Ki: 洗8s+采10样本80ms节拍)
 *            ≈5个≥目标→阶段3阶跃体检精调(10→15→10rpm测超调/稳态误差,
 *            保守修调Ki+Kp×1.35边际试探, 摆动只打印不动增益)→零位+Kp/Ki/FF
 *            全部自动入库, 开机直读Flash(代码默认被掩盖, 不改代码不重烧);
 *            散布只打印不设门(用户规程无此判据);
 *   'gs\n' = 当前RAM值(Kp/Ki/FF+电零位)手动入库; 'gc\n'清记录回退代码默认;
 *   'gv\n' = RAM/Flash对照(只打印, 不动电机不碰Flash)。
 * 断电安全: 擦/写中途掉电最坏=记录残缺→下次CRC不过→回退代码默认, 不带伤运行。
 *
 * !!重装后流程就是一条: 发'gt'(零位已并入本命令就地重校, 旧的'gc清记录+
 * 烧CONST=0版重校'流程已废除)。gt跑完即定案, 无需改代码/重烧/再发命令!!
 */

#ifndef __GAINSTORE_H
#define __GAINSTORE_H

#include "stm32f10x.h"

#define GS_PAGE_ADDR    0x0800FB00UL   /* 倒数第二页1KB(末页是mechzero), IROM缩到0xFB00后代码不会侵占 */
#define GS_MAGIC        0x31534750UL   /* 字节序列"PGS1": 区分0xFF/垃圾/旧记录 */
#define GS_VER          2               /* v2: +zero_elc电零位(v1仅Kp/Ki/FF, 已清库不存在旧记录兼容问题) */
#define GS_BRAKE_MS     300            /* gs/gc/gt写前短路制动+喂AS5600滤波窗口ms */

/* 量程护栏(读+存双向校验): 出界=记录判废回退代码默认; NaN落在区间判false天然拦截 */
#define GS_KP_MIN   0.0001f
#define GS_KP_MAX   1.0f
#define GS_KI_MIN   0.0f
#define GS_KI_MAX   0.5f
#define GS_FF_MIN   0.0f
#define GS_FF_MAX   1.0f
#define GS_ZERO_MIN 0.0f               /* 电零位度(M1_ZERO_CONST语义): [0,360] */
#define GS_ZERO_MAX 360.0f

/* 增益+零位记录(28字节=14半字, 页首偏移0; 字段小端手工拼装, 浮点按IEEE754位模式) */
struct GS_Rec {
    uint32_t magic;        /* GS_MAGIC */
    uint16_t ver;          /* 布局版本 */
    uint16_t cals;         /* 累计入库次数(擦写寿命观测, F1额定1万次) */
    float    kp;           /* 速度环Kp A/rpm */
    float    ki;           /* 速度环Ki A/(rpm·s) */
    float    ff;           /* 摩擦前馈常数A */
    float    zero_elc;     /* 电零位度(=M1_ZERO_CONST: 上电直读免三点校准, FOC_Init内>0即跳校准) */
    uint16_t crc;          /* CRC16-CCITT(0x1021/初值0xFFFF), 覆盖前24字节 */
    uint16_t rsvd;         /* 编程0xFFFF凑整28字节 */
};

extern volatile uint8_t M1_Gain_Req;     /* 'gs'置1/'gc'置2/'gv'置3: USART1 ISR置, GainStore_Service消费 */
extern volatile uint8_t M1_Gain_Tune_Req;/* 'gt'置1: USART1 ISR置, GainTune_Service(MODE3主循环)消费 */

void    GainStore_Init(void);     /* 上电读Flash一次, 有效则覆盖main.c增益+零位默认+打印状态行(须在FOC_Init前) */
void    GainStore_Service(void);  /* MODE3主循环每周期调用(gs/gc/gv), 无请求零开销 */
void    GainTune_Service(void);   /* MODE3主循环每周期调用(gt), 无请求零开销; 阻塞~3-9min */
uint8_t GainStore_Read(struct GS_Rec *out);                            /* 1=记录全项校验通过 */
uint8_t GainStore_Write(float kp, float ki, float ff, float zero_elc); /* 1=擦+写+读回验证通过 */

#endif
