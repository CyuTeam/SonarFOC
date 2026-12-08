/**
 * @file    pwm_in.c
 * @brief   PWM油门输入捕获模块实现 —— EXTI0双沿 + TIM4自由跑时基
 *          (2026-11-28从git历史0c27adb^回归, V2.0板注释修订; 恢复背景见
 *          main.c/上一版"船体主控PWM油门输入本轮已删"注)
 *          PA0(下拉输入)接CangyuShip船体主控电调PWM输出(Thruster_Task.c
 *          TIM1 CH1左/CH2右, 50Hz/1000~2000us舵机帧, 1500us=停), 上升沿记
 *          时间戳→周期, 下降沿算脉宽→合法性判定, 有效才更新PWMIN_PulseUs。
 *
 *          为什么不用TIM2_CH1硬件捕获: PA0虽是TIM2_CH1复用脚, 但V2.0板
 *          TIM2已作15kHz控制节拍时基(ARR=2399, TIM.c FOC_TIM_Init), 时基
 *          被占, 测不了ms级脉宽; TIM4空闲, 故只用其计数器作1MHz自由跑
 *          时间戳, 边沿检测交EXTI0(50Hz输入仅100次中断/s, 负担可忽略)。
 *
 *          时间戳16位@1µs回绕65.5ms > 最大周期30ms, uint16减法天然回绕安全。
 *          上电后首帧周期值无效(首上升沿无基准), 会被合法性窗口拦截,
 *          第二帧起正常(50Hz下仅多等20ms)。
 */

#include "stm32f10x.h"
#include "pwm_in.h"

volatile uint16_t PWMIN_PulseUs = 1500;   /* 初值=停止位: 上电未收到帧前油门安全 */
volatile uint16_t PWMIN_PeriodUs = 20000;
volatile uint8_t  PWMIN_NewFrame = 0;

/* 捕获初始化: TIM4时基 + PA0 EXTI双沿中断 */
void PWMIN_Init(void)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	GPIO_InitTypeDef GPIO_InitStructure;
	EXTI_InitTypeDef EXTI_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);

	/* TIM4: 72分频→1MHz计数, 16位自由跑, 纯时基(无中断/无输出) */
	TIM_TimeBaseStructInit(&TIM_TimeBaseInitStructure);
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 0xFFFF;
	TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;
	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);
	TIM_Cmd(TIM4, ENABLE);

	/* PA0下拉输入: 断线/对端未上电时保持低电平→无沿→失控保护自然触发 */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	/* PA0 → EXTI线0, 双沿触发 */
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
	EXTI_InitStructure.EXTI_Line = EXTI_Line0;
	EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStructure);

	/* 抢占1: 低于TIM2(0, 15kHz控制节拍)与USART2(0), 边沿中断不打断控制环 */
	NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

/**
 * @brief  PA0边沿中断: 上升沿记基准(算周期), 下降沿算脉宽+合法性判定
 * @note   50Hz输入=100次中断/s; 读引脚电平区分沿(TIM4时基在EXTI前已使能)
 */
void EXTI0_IRQHandler(void)
{
	static uint16_t rise_ts = 0;        /* 最近上升沿时间戳 */
	static uint16_t rise_last = 0;      /* 上一次上升沿时间戳(算周期) */
	static uint8_t  rise_seen = 0;      /* 1=已见上升沿, 等下降沿 */

	if (EXTI_GetITStatus(EXTI_Line0) != RESET)
	{
		uint16_t now = (uint16_t)TIM4->CNT;

		if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == Bit_SET)   /* 上升沿 */
		{
			rise_last = rise_ts;
			rise_ts = now;
			rise_seen = 1;
		}
		else if (rise_seen)                                        /* 下降沿 */
		{
			uint16_t pulse = now - rise_ts;      /* uint16回绕安全 */
			uint16_t period = rise_ts - rise_last;
			rise_seen = 0;

			if (pulse >= PWMIN_PULSE_MIN && pulse <= PWMIN_PULSE_MAX &&
			    period >= PWMIN_PERIOD_MIN && period <= PWMIN_PERIOD_MAX)
			{
				PWMIN_PulseUs = pulse;      /* 合法帧才更新油门/周期 */
				PWMIN_PeriodUs = period;
				PWMIN_NewFrame = 1;         /* 通知OpenLoop_ESC: 链路活着 */
			}
		}
		EXTI_ClearITPendingBit(EXTI_Line0);
	}
}
