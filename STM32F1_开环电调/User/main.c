/**
 * @file    main.c
 * @brief   开环V/F电调主循环(仿STM32F1FOC_SVPWM工程, 替换CangyuShip两路外购电调)
 *          2026-11-23按FOC驱动V2.0板改: 六步换相 + 新引脚。
 *
 *          输入: 船体主控PWM油门PA0(pwm_in.c捕获, 2026-12-18上船接入):
 *                50Hz/1000~2000us舵机帧, 1500us=停, 线性双向映射油门±1
 *                (1000us=满倒车/2000us=满前进), 断链500ms失控保护归零;
 *                链路活时PWM优先, 未接线(台架)时串口'V'全权
 *                调试串口USART2(PA2/PA3) CSV命令(Serial.c解析):
 *                'V±油门\n'(-1~+1, 如V0.5=50%前进, V0停) / 'B电压V\n'(恒压覆盖)
 *                / 'F频率Hz\n'(满油门电频率上限, 冲最高转速) / 'D爬升率Hz/s\n'
 *                (1~100, D0回编译默认; 12-08失步排查A/B爬升率用)
 *                / 'A超前角°\n'(0~40换相超前, A0关; B10@0.7仍失步判相位滞后)
 *          输出: 开环V/F六步换相(OpenLoop_ESC.c) → 上桥H三路15kHz中心对齐PWM
 *                (TIM1: A=PA10, B=PA9, C=PA8) + 下桥L三路GPIO(A=PB15, B=PB14,
 *                C=PB13); 每扇区两相导通, 浮空相双低(防第三相分流发热);
 *                换相先断后通防直通(见OpenLoop_ESC.c), FD6288T无EN脚
 *          节拍: TIM2 15kHz更新中断置TIM2_Flag → 本循环执行OpenLoop_Tick
 */

#include "stm32f10x.h"                  // Device header
#include "DFOC.h"
#include "TIM.h"
#include "Delay.h"
#include "Protocol.h"
#include "Serial.h"
#include "pwm_in.h"
#include "OpenLoop_ESC.h"

int main(void)
{
	Serial_Init(115200);
	PWMIN_Init();      /* PA0船体PWM油门捕获(EXTI0双沿+TIM4时基), 见pwm_in.c */
	OpenLoop_Init();   /* 六路桥臂输出(TIM1上桥PWM+下桥GPIO) + TIM2 15kHz节拍 */
	Systick_CountMode();
	FOC_TIM_Init();    /* TIM2 15kHz标志位中断(计数器峰值) */

	while (1)
	{
		if (TIM2_Flag)
		{
			TIM2_Flag = 0;
			OpenLoop_Tick();   /* 串口油门+V/F状态机+遥测填充 */
			SendDataPacket();  /* CSV遥测(Protocol.c, ~50Hz) */
		}
	}
}
