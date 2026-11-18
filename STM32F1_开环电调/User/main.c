/**
 * @file    main.c
 * @brief   开环V/F电调主循环(仿STM32F1FOC_SVPWM工程, 替换CangyuShip两路外购电调)
 *
 *          输入: PA0 PWM油门(pwm_in.c捕获) ← CangyuShip主控TIM1电调信号
 *                (50Hz舵机帧, 1500us停/1000us全速倒车/2000us全速前进,
 *                 双向约定与Thruster_Task.c的MOTOR_AsternMAX/STOP/AheadMAX一致)
 *          输出: 开环V/F(OpenLoop_ESC.c) → SetPhaseVoltage扇区法SVPWM(复用DFOC.c)
 *                → 三相15kHz中心对齐PWM: PA7=A相, PA6=B相, PA3=C相
 *                (无互补/死区, 外部DRV栅驱芯片负责; DRV EN=PA2, nFAULT=PC14)
 *          节拍: TIM2峰值中断(零矢量中心)置TIM2_Flag → 本循环执行OpenLoop_Tick
 *
 *          台架调试: PWM无输入时串口'V±油门\n'直接给定(如V0.5=50%前进,
 *          V-0.5=50%倒车), 命令保持至下一条(V0停转); 有PWM输入时PWM优先
 */

#include "stm32f10x.h"                  // Device header
#include "DFOC.h"
#include "TIM.h"
#include "Protocol.h"
#include "Serial.h"
#include "OpenLoop_ESC.h"

/* M1电机参数区: 开环V/F不使用电流/速度环, 定义仅为满足DFOC.c链接(勿删);
   V/F参数(频率/电压/斜率/死区)在OpenLoop_ESC.c参数区, 换电机改那边 */
int M1_PP = 7, M1_DIR = 1;         /* 极对数; 方向(开环仅遥测rpm用) */
float M1_RS = 4.1f;                /* 相电阻Ω */
float M1_LS = 0.0025f;             /* 相电感H */
float M1_CUR_BW = 800.0f;          /* 电流环带宽rad/s */
float M1_SPD_KP = 0.0015f;         /* 速度环Kp(A/rpm) */
float M1_SPD_KI = 0.003f;          /* 速度环Ki(A/(rpm·s)) */
float M1_SPD_TF = 0.008f;          /* 测速LPF时间常数s */
float M1_SPD_FF = 0.032f;          /* 静摩擦前馈电流A */
float M1_POS_KP = 0.05f;           /* 位置环P增益rpm/count */
float M1_POS_RPMLIM = 30.0f;       /* 位置环输出限幅rpm */

float M1_Spd_Target = 0;           /* 遥测列(开环=油门命令, Protocol.c引用) */

int main(void)
{
	Serial_Init(115200);
	Motor_en();        /* DRV使能(PA2): 上电三相CCR=0=零矢量, 安全 */
	OpenLoop_Init();   /* 三相PWM/ADC电流采样(PB0/PB1)/零飘校准/PA0油门捕获 */
	Systick_CountMode();
	FOC_TIM_Init();    /* TIM2 15kHz标志位中断(计数器峰值=零矢量中心) */

	while (1)
	{
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;
			OpenLoop_Tick();   /* 油门仲裁+V/F状态机+失控保护+遥测填充 */
			SendDataPacket();  /* CSV遥测(~12.5Hz, Protocol.c里mute控制) */
		}
	}
}
