/**
 * @file    DFOC.c
 * @brief   双电机FOC(磁场定向控制)主控模块实现
 *          包含: Clarke/Park逆变换(SVPWM简化版)、电角度计算、
 *          三环控制(角度/速度/电流)、传感器校准、串口数据打印
 *          控制周期由外部定时中断驱动
 */

#include "stm32f10x.h"
#include "DFOC.h"

/* 数学常量 */
#define PI         3.14159265359f
#define _3PI_2     4.71238898f       /* 3*PI/2 */
#define _1_SQRT3 	 0.57735026919f    /* 1/sqrt(3) */
#define _2_SQRT3   1.15470053838f    /* 2/sqrt(3) */

/* 双电机实例 */
struct Motor_ M0 = {0};
struct Motor_ M1 = {1};

/* PID控制器参数: {Kp, Ki, Kd} */
float nowkp = 0, nowki = 0, nowkd = 0;  /* 实时PID参数(调试器修改) */
struct _PID M0_ANG_PID = {2.8, 80, 0};    /* 电机0角度环 P, I, D *///3 0 0
struct _PID M0_VEL_PID = {1.5, 2.2, 0.01};//1.5,2.2,0.01
struct _PID M0_CUR_PID = {2, 200, 0};
struct _PID M1_ANG_PID = {2.8, 80, 0};    /* 电机1角度环 P, I, D *///3 0 0 
struct _PID M1_VEL_PID ={1.5, 2.2, 0.01};
struct _PID M1_CUR_PID = {2, 200, 0};

/* 低通滤波器: {Tf时间常数} */
struct LOWPASS M0_CUR_Filter = {0.01};  /* 电机0电流滤波器 Tf */
struct LOWPASS M0_VEL_Filter = {0.1};
struct LOWPASS M1_CUR_Filter = {0.01};  /* 电机1电流滤波器 Tf */
struct LOWPASS M1_VEL_Filter = {0.1};

/* 双传感器实例 */
struct AS5600_Sensor Angle_Sensor0 = {0};
struct AS5600_Sensor Angle_Sensor1 = {1};

struct Current_Sensor Current_Sensor0 = {0};
struct Current_Sensor Current_Sensor1 = {1};

float voltage_limit = 24;               /* 相电压幅值限制(随母线24V) */
float voltage_power_supply = 0;         /* 电源电压 */
float M0_zero_elc_Angle = 0, M1_zero_elc_Angle = 0;  /* 电机零电角度(校准值) */
float M0_Iq_raw = 0, M1_Iq_raw = 0;    /* 电机原始Iq电流(未滤波), 正比于扭矩 */
float M0_Uq = 0, M1_Uq = 0;            /* 电流环输出电压Uq(调试观测: 顶到±7.5V限幅=电压天花板) */

extern int M0_PP , M0_DIR ;             /* 电机0极对数/方向 */
extern int M1_PP , M1_DIR ;

float velocity_limit = 60;              /* 速度环限幅: 60rad/s≈573rpm, 覆盖500rpm(52.36rad/s)目标 */
float angle_deadband = 5;               /* 角度环死区(编码器原始值)，±5以内不输出 */

/* 电机使能: PA8输出低电平使能电机驱动 */
void Motor_en()
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);

	GPIO_SetBits(GPIOA, GPIO_Pin_8);
}

//限制幅值
float constrain(float amt, float low, float high)
{
	 return ((amt<low)?(low):((amt)>(high)?(high):(amt)));
}

//将角度归化到0-2PI
float normalizeAngle(float angle)
{
	float a = fmod(angle, 2*PI);
	return ((a>=0) ? a : (a + 2*PI));
}

/* 获取电机0电角度 = 机械角度 * 极对数 * 方向 - 零位偏移 */
float M0_electricAngle(void)
{
	return normalizeAngle((GetAngle_NoTrack(&Angle_Sensor0) * M0_PP * M0_DIR) - M0_zero_elc_Angle);
}

/* 获取电机1电角度 */
float M1_electricAngle(void)
{
	return normalizeAngle((GetAngle_NoTrack(&Angle_Sensor1) * M1_PP * M1_DIR) - M1_zero_elc_Angle);
}

/* 设置PWM占空比: 将三相电压限幅后转换为占空比输出到定时器 */
void SetPwm(int Mot_num, float Ua, float Ub, float Uc)
{
	float U_a=0.0;
	float U_b=0.0;
	float U_c=0.0;

	U_a = constrain(Ua, 0.0f, voltage_limit);
	U_b = constrain(Ub, 0.0f, voltage_limit);
	U_c = constrain(Uc, 0.0f, voltage_limit);

	if(Mot_num == 0)
	{
		M0.dc_a = constrain(U_a / voltage_power_supply, 0.0f, 1.0f);
		M0.dc_b = constrain(U_b / voltage_power_supply, 0.0f, 1.0f);
		M0.dc_c = constrain(U_c / voltage_power_supply, 0.0f, 1.0f);

		M0_PWM_A(M0.dc_a * 4800.0f);  // TIM2 ARR=4800-1, 频率15kHz
		M0_PWM_B(M0.dc_b * 4800.0f);
		M0_PWM_C(M0.dc_c * 4800.0f);
	}
	else if(Mot_num == 1)
	{
		M1.dc_a = constrain(U_a / voltage_power_supply, 0.0f, 1.0f);
		M1.dc_b = constrain(U_b / voltage_power_supply, 0.0f, 1.0f);
		M1.dc_c = constrain(U_c / voltage_power_supply, 0.0f, 1.0f);

		M1_PWM_A(M1.dc_a * 4800.0f);
		M1_PWM_B(M1.dc_b * 4800.0f);
		M1_PWM_C(M1.dc_c * 4800.0f);
	}
}

/* FOC核心: 逆Park变换 + SPWM -> 三相电压 */
void SetPhaseVoltage(struct Motor_ *Motor, float Uq, float angle_el)
{
	/* 逆Park变换: Uq,Ud(默认0) -> Ualpha, Ubeta */
	Motor->Ualpha = -Uq*sin(angle_el);
	Motor->Ubeta = Uq*cos(angle_el);

	/* SPWM: Ualpha,Ubeta -> Ua,Ub,Uc (注入三次谐波等效SVPWM) */
	Motor->Ua = Motor->Ualpha + voltage_power_supply / 2;
	Motor->Ub = (sqrt(3)*Motor->Ubeta - Motor->Ualpha) / 2 + voltage_power_supply / 2;
	Motor->Uc = -(Motor->Ualpha + sqrt(3)*Motor->Ubeta) / 2 + voltage_power_supply / 2;

	SetPwm(Motor->Mot_num, Motor->Ua,Motor->Ub,Motor->Uc);
}

/* Clarke变换 + Park变换: 三相电流 -> Iq (交轴电流，与转矩成正比) */
float cal_Iq_Id(float current_a,float current_b,float angle_el)
{
  float I_alpha = current_a;
  float I_beta = _1_SQRT3 * current_a + _2_SQRT3 * current_b;  /* Clarke变换 */

  float ct = cos(angle_el);
  float st = sin(angle_el);
  float I_q = I_beta * ct - I_alpha * st;                       /* Park变换，Id默认忽略 */

	
  return I_q;
}

/* 传感器校准: 给电机通小电流定位到零点，记录零电角度偏移 */
void Check_Sensor(void)
{
	SetPhaseVoltage(&M0, 3, _3PI_2);      /* Uq=3V, 电角度=270°定位 */
	delay_ms(3000);
	M0_zero_elc_Angle = M0_electricAngle();  /* 记录当前电角度偏移 */
	SetPhaseVoltage(&M0, 0, _3PI_2);      /* 关闭输出 */
	delay_ms(500);

	SetPhaseVoltage(&M1, 3, _3PI_2);
	delay_ms(3000);
	M1_zero_elc_Angle = M1_electricAngle();
	SetPhaseVoltage(&M1, 0, _3PI_2);
	delay_ms(500);
}

/* FOC系统初始化: PWM/ADC/电流/编码器初始化 + 传感器校准 */
void FOC_Init(float power)
{
	voltage_power_supply = power;
	PWM_Init();
	AD_Init();
	CurrSense_Init(&Current_Sensor0);
	CurrSense_Init(&Current_Sensor1);
	AS5600_Init();
	Check_Sensor();
}

/* ---------- 电机0控制接口 ---------- */

/* 电流环: 读取相电流 → Clarke/Park → 低通滤波 → PID → 输出电压 */
void M0_Set_CurTorque(float Target)
{
	float angle = M0_electricAngle();
	GetPhaseCurrent(&Current_Sensor0);
	M0_Iq_raw = cal_Iq_Id(Current_Sensor0.I_a, Current_Sensor0.I_b, angle);
	M0_Uq = PID_Controller(&M0_CUR_PID, (Target - Lowpassfilter(&M0_CUR_Filter, M0_Iq_raw)));
	SetPhaseVoltage(&M0, M0_Uq, angle);
}

float in = 0;
/* 速度环: 编码器测速 → 低通滤波 → PID → 电流环 */
void M0_Set_Velocity(float Target)
{
	 
	Angle_Sensor0.velocity = Lowpassfilter(&M0_VEL_Filter, GetVelocity(&Angle_Sensor0));
	in = SpeedPID_Controller(&M0_VEL_PID, M0_DIR*(constrain(Target, -velocity_limit, velocity_limit) - Angle_Sensor0.velocity));
//	M0_VEL_PID.Kp = nowkp;
//	M0_VEL_PID.Ki = nowki;
//	M0_VEL_PID.Kd = nowkd;
	//printf("%.1f,%.1f\r\n", Target, Angle_Sensor0.velocity);
	//M0_Set_CurTorque();
//	Serial_SendFloatNumber(in,5,2);
//	Serial_SendString("\r\n");
	M0_Set_CurTorque(in);
}

float now;
float raw;

/* 角度环(三环嵌套): 角度PID → 速度环 */
/* Target: 0~4095 编码器原始值 */
void M0_Set_Velocity_Angle(float Target)
{
	Set_Ang_Sensor(Angle_Sensor0.Mot_num);
	float raw_now = AS5600_GetRawData();    // 原始值 0~4095

	float error = Target - raw_now;
	// 过零处理: 误差超过半圈走反向短路径
	if (error > 2048)       error -= 4096;
	else if (error < -2048) error += 4096;

		// 位置死区: 正负angle_deadband编码值以内不输出力矩
		//if (fabs(error) < angle_deadband) error = 0;

	// DEBUG: 打印目标值和实际值
	//printf("%.1f,%.1f,%.1f\r\n", Target, raw_now, error);

//	// 实时同步PID参数(调试器中修改nowkp/nowki/nowkd即可生效)
//	M0_ANG_PID.Kp = nowkp;
//	M0_ANG_PID.Ki = nowki;
//	M0_ANG_PID.Kd = nowkd;

	// 误差转为弧度送入PID (PID参数和速度环不变)
	M0_Set_Velocity(AnglePID_Controller(&M0_ANG_PID, error * (2.0f * PI / 4096.0f)));
}

/* ---------- 电机1控制接口 ---------- */

/* 电机1电流环 */
void M1_Set_CurTorque(float Target)
{
	float angle = M1_electricAngle();
	GetPhaseCurrent(&Current_Sensor1);
	M1_Iq_raw = cal_Iq_Id(Current_Sensor1.I_a, Current_Sensor1.I_b, angle);
	M1_Uq = PID_Controller(&M1_CUR_PID, (Target - Lowpassfilter(&M1_CUR_Filter, M1_Iq_raw)));
	SetPhaseVoltage(&M1, M1_Uq, angle);
}

/* 电机1速度环 */
void M1_Set_Velocity(float Target)
{
	Angle_Sensor1.velocity = Lowpassfilter(&M1_VEL_Filter, GetVelocity(&Angle_Sensor1));
	M1_Set_CurTorque(SpeedPID_Controller(&M1_VEL_PID, M1_DIR*(constrain(Target, -velocity_limit, velocity_limit) - Angle_Sensor1.velocity)));
}

/* 电机1角度环(三环嵌套): 角度PID → 速度环 */
void M1_Set_Velocity_Angle(float Target)
{
	Set_Ang_Sensor(Angle_Sensor1.Mot_num);
	float raw1_now = AS5600_GetRawData();    // 原始值 0~4095

	float error1 = Target - raw1_now;
	// 过零处理: 误差超过半圈走反向短路径
	if (error1 > 2048)       error1 -= 4096;
	else if (error1 < -2048) error1 += 4096;

	// DEBUG: 打印目标值和实际值
//	printf("%.1f,%.1f,%.1f\r\n", Target, raw_now, error);
		//if (fabs(error1) < angle_deadband) error1 = 0;
//	// 实时同步PID参数(调试器中修改nowkp/nowki/nowkd即可生效)
//	M0_ANG_PID.Kp = nowkp;
//	M0_ANG_PID.Ki = nowki;
//	M0_ANG_PID.Kd = nowkd;

	// 误差转为弧度送入PID (PID参数和速度环不变)
	M1_Set_Velocity(AnglePID_Controller(&M1_ANG_PID, error1 * (2.0f * PI / 4096.0f)));
}

/* 串口数据打印: 输出双电机角度值用于调试 */
void DataPrint(void)
{
	/*********三相电流波形***********/
//	Serial_SendFloatNumber(Current_Sensor0.I_a,3, 2);
//	Serial_SendString(",");
//	Serial_SendFloatNumber(Current_Sensor0.I_b,3, 2);
//	Serial_SendString(",");
//	Serial_SendFloatNumber(Current_Sensor0.I_b+Current.I_a,3, 2);

//	Serial_SendFloatNumber(Current_Sensor1.I_a,3, 2);
//	Serial_SendString(",");
//	Serial_SendFloatNumber(Current_Sensor1.I_b,3, 2);
//	Serial_SendString(",");
//	Serial_SendFloatNumber(Current_Sensor1.I_b+Current.I_a,3, 2);

	/*********实际角度值***********/
	Serial_SendFloatNumber(Angle_Sensor0.Angle,3, 2);
	Serial_SendString(",");
	Serial_SendFloatNumber(Angle_Sensor1.Angle,3, 2);

	/*********实际速度值***********/
//	Serial_SendFloatNumber(Angle_Sensor0.velocity,3, 2);
//	Serial_SendString(",");
//	Serial_SendFloatNumber(Angle_Sensor1.velocity,3, 2);

	Serial_SendString("\n");
}
