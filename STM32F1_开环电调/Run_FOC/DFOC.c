/**
 * @file    DFOC.c
 * @brief   纯SVPWM调制核(2026-11-20极简化): 逆Park + 扇区法SVPWM → 三相占空比。
 *          FOC闭环/编码器/电流采样/DRV故障互锁均已删除。
 *          2026-11-23六步改版: OpenLoop_ESC.c已改用六步换相(两相导通),
 *          SetPhaseVoltage不再被调用, 保留作台架A/B对比(换回正弦驱动时
 *          把OpenLoop_ESC.c的OL_SectorDrive换回SetPhaseVoltage即可);
 *          Motor_en(DRV使能PA2)已删 —— 新板FD6288无EN脚, PA2归USART2_TX。
 */

#include "stm32f10x.h"
#include "DFOC.h"

/* 数学常量 */
#define PI         3.14159265359f
#define SQRT3      1.73205080757f    /* sqrt(3) */

/* M1实例(调试观测) */
struct Motor_ M1 = {0};

float voltage_power_supply = 0;         /* 母线电压V(OpenLoop_Init设定) */
float M1_Uq = 0;                        /* 当前输出电压V(遥测) */

//限制幅值
float constrain(float amt, float low, float high)
{
	 return ((amt<low)?(low):((amt)>(high)?(high):(amt)));
}

/* SVPWM线性区电压上限 = Vbus/√3 (24V母线 ≈ 13.86V, SPWM只有Vbus/2=12V) */
float UQ_Limit(void)
{
	return voltage_power_supply / SQRT3;
}

/* SVPWM调制核心: 逆Park(Ud,Uq) + 扇区法SVPWM
   对逆Park输出的空间矢量做6基本矢量解算: X/Y/Z判扇区 → 相邻矢量作用时间t1/t2
   → 零矢量对半分 → 合成三相Tcm占空比; 七段式开关序列由中心对齐计数器硬件自动生成;
   Ud=0时逆Park退化为纯角度旋转矢量, 开环V/F即以此方式驱动 */
void SetPhaseVoltage(float Ud, float Uq, float angle_el)
{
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
