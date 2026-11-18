/**
 * @file    pwm.c
 * @brief   PWM驱动模块实现 —— 中心对齐 + 双定时器锁相
 *          M1三相PWM: TIM3_CH2(PA7/A相) + TIM3_CH1(PA6/B相) + TIM2_CH4(PA3/C相)
 *          改版A/C引脚互换(旧版A=PA3/C=PA7), 仅通道↔相的映射对调;
 *          两个定时器均为中心对齐模式1, ARR=2399 → 15kHz
 *
 *          同步方案(M1三相跨两个定时器, 必须锁相否则零矢量中心不存在):
 *            TIM2为主, TRGO=Update(计数器峰值=零矢量中心);
 *            TRGO同时作为ADC注入组的硬件触发源 → 采样与控制中断严格同瞬间;
 *            TIM3用"谷底捕获"法同步: 等TIM2计数到谷底(向上计数段), 复制CNT同向启动,
 *            误差<50ns(开关振铃时长量级以下, 可忽略)。
 *
 *          开环电调板: PA0改为PWM油门输入(见pwm_in.c, EXTI0+TIM4时基),
 *          PA1仍配置为推挽输出恒低(残留半桥输入钳到零矢量安全态)。
 *          PA2改版转为DRV EN(见DFOC.c Motor_en), 不再钳位。
 */

#include "stm32f10x.h"
#include "pwm.h"

/* PWM初始化: TIM2+TIM3中心对齐15kHz, TIM3锁相启动 */
void PWM_Init(void)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2,ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);

	/* PA3/PA6/PA7复用推挽输出(M1三相PWM) */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3|GPIO_Pin_6|GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);

	/* PA1推挽输出恒低: 残留半桥输入钳到低侧零矢量(安全态);
	   PA0不再钳位——开环电调板改作PWM油门输入脚(下拉输入, 见pwm_in.c) */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
	GPIO_Init(GPIOA,&GPIO_InitStructure);
	GPIO_ResetBits(GPIOA, GPIO_Pin_1);

	/*******时基: 中心对齐模式1(更新事件在计数器峰值=零矢量中心)*******/
	TIM_TimeBaseStructInit(&TIM_TimeBaseInitStructure);
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_CenterAligned1;
	TIM_TimeBaseInitStructure.TIM_Period = 2400 - 1;     /* 72MHz/(2*2400)=15kHz */
	TIM_TimeBaseInitStructure.TIM_Prescaler = 1 - 1;
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;

	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);

	/* TIM2 TRGO=Update: 峰值时刻脉冲, 供ADC注入组触发(JEXTSEL=T2_TRGO) */
	TIM_SelectOutputTrigger(TIM2, TIM_TRGOSource_Update);

	/*******输出通道: PWM1模式 + 预装载(CCR在更新事件锁存, 防毛刺)*******/
	TIM_OCStructInit(&TIM_OCInitStructure);
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_Pulse = 0;                   /* 初始0%占空比=零矢量, 上电不驱动 */

	/* TIM2_CH4(PA3): M1 C相(改版互换, TRGO触发链与锁相不变) */
	TIM_OC4Init(TIM2,&TIM_OCInitStructure);
	TIM_OC4PreloadConfig(TIM2, TIM_OCPreload_Enable);

	/* TIM3_CH1(PA6): M1 B相; TIM3_CH2(PA7): M1 A相(改版互换) */
	TIM_OC1Init(TIM3,&TIM_OCInitStructure);
	TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
	TIM_OC2Init(TIM3,&TIM_OCInitStructure);
	TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);

	/* ARR预装载使能: ARR只在更新事件生效, 两定时器ARR永不改, 保险起见 */
	TIM_ARRPreloadConfig(TIM2, ENABLE);
	TIM_ARRPreloadConfig(TIM3, ENABLE);

	TIM_Cmd(TIM2, ENABLE);

	/* 谷底捕获同步TIM3: 等TIM2处于谷底附近且向上计数段,
	   复制CNT同向启动 → 两计数器锁相(同钟同ARR, 永不漂移) */
	while (!((TIM2->CNT < 50) && ((TIM2->CR1 & TIM_CR1_DIR) == 0)));
	TIM3->CNT = TIM2->CNT;
	TIM_Cmd(TIM3, ENABLE);
}

/* ---- M1 PWM通道写(改版A/C引脚互换后的映射) ---- */
/* M1 A相: TIM3 CH2 (PA7, 原C相脚) */
void M1_PWM_A(float Compare)
{
	TIM_SetCompare2(TIM3, (uint16_t)Compare);
}

/* M1 B相: TIM3 CH1 (PA6, 未动) */
void M1_PWM_B(float Compare)
{
	TIM_SetCompare1(TIM3, (uint16_t)Compare);
}

/* M1 C相: TIM2 CH4 (PA3, 原A相脚) */
void M1_PWM_C(float Compare)
{
	TIM_SetCompare4(TIM2, (uint16_t)Compare);
}
