/**
 * @file    pwm.c
 * @brief   PWM驱动模块实现 —— 中心对齐 + 双定时器锁相
 *          M1三相PWM: TIM3_CH1(PA6/B相, 两板不变) + A/C两相映射随板版pwm.h M1_BOARD_V2:
 *            改版板 A=TIM3_CH2(PA7)/C=TIM2_CH4(PA3); 旧板 A=TIM2_CH4(PA3)/C=TIM3_CH2(PA7)
 *          两个定时器均为中心对齐模式1, ARR=2399 → 15kHz
 *
 *          同步方案(M1三相跨两个定时器, 必须锁相否则零矢量中心不存在):
 *            TIM2为主, TRGO=Update(计数器峰值=零矢量中心);
 *            TRGO同时作为ADC注入组的硬件触发源 → 采样与控制中断严格同瞬间;
 *            TIM3用"谷底捕获"法同步: 等TIM2计数到谷底(向上计数段), 复制CNT同向启动,
 *            误差<50ns(开关振铃时长量级以下, 可忽略)。
 *
 *          M0已删除: PA0/PA1配置为推挽输出恒低, M0半桥保持零矢量安全态。
 *          改版板PA2转为DRV EN(见DFOC.c Motor_en)不再钳位; 旧板PA2仍属M0残留, 一并钳低。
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

	/* PA0/PA1推挽输出恒低: M0残留半桥输入钳到低侧零矢量(安全态);
	   旧板PA2同属M0残留一并钳低, 改版板PA2=DRV EN由Motor_en接管 */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
#if M1_BOARD_V2
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0|GPIO_Pin_1;
	GPIO_Init(GPIOA,&GPIO_InitStructure);
	GPIO_ResetBits(GPIOA, GPIO_Pin_0|GPIO_Pin_1);
#else
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2;
	GPIO_Init(GPIOA,&GPIO_InitStructure);
	GPIO_ResetBits(GPIOA, GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2);
#endif

	/*******时基: 中心对齐模式1(更新事件在计数器峰值=零矢量中心)*******/
	TIM_TimeBaseStructInit(&TIM_TimeBaseInitStructure);
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_CenterAligned1;
	TIM_TimeBaseInitStructure.TIM_Period = 360 - 1;     /* 72MHz/(2*2400)=15kHz */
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

	/* TIM2_CH4(PA3): 改版板=C相/旧板=A相(TRGO触发链与锁相不变) */
	TIM_OC4Init(TIM2,&TIM_OCInitStructure);
	TIM_OC4PreloadConfig(TIM2, TIM_OCPreload_Enable);

	/* TIM3_CH1(PA6): B相(两板不变); TIM3_CH2(PA7): 改版板=A相/旧板=C相 */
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

/* ---- M1 PWM通道写(A/C↔通道映射由pwm.h的M1_BOARD_V2选板, B相两板不变) ---- */
#if M1_BOARD_V2
/* 改版板: A相=TIM3 CH2(PA7), C相=TIM2 CH4(PA3) */
void M1_PWM_A(float Compare)
{
	TIM_SetCompare2(TIM3, (uint16_t)Compare);
}

void M1_PWM_B(float Compare)
{
	TIM_SetCompare1(TIM3, (uint16_t)Compare);
}

void M1_PWM_C(float Compare)
{
	TIM_SetCompare4(TIM2, (uint16_t)Compare);
}


#else
/* 旧板: A相=TIM2 CH4(PA3), C相=TIM3 CH2(PA7) */
void M1_PWM_A(float Compare)
{
	TIM_SetCompare4(TIM2, (uint16_t)Compare);
}

void M1_PWM_B(float Compare)
{
	TIM_SetCompare1(TIM3, (uint16_t)Compare);
}

void M1_PWM_C(float Compare)
{
	TIM_SetCompare2(TIM3, (uint16_t)Compare);
}
#endif
