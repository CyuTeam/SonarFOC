/**
 * @file    pwm.c
 * @brief   六路桥臂输出驱动实现(FOC驱动V2.0板, 2026-11-23按新原理图改版)
 *          上桥H: TIM1三路15kHz中心对齐PWM(CCR预装载防毛刺)
 *            A相=PA10/CH3, B相=PA9/CH2, C相=PA8/CH1
 *          下桥L: PB15/PB14/PB13推挽GPIO(分别A/B/C相), 初始化恒低
 *          FD6288T输入自带下拉 → 复位到代码接管前全桥关断, 上电安全
 *
 *          ★死区说明: 下桥PB13/14/15无TIM1_CHxN复用(CHxN脚PA7/PB0/PB1
 *          这版板已划给ADC), 同桥臂硬件互补PWM+硬件死区本板不可实现;
 *          六步换相制下同桥臂H/L不同时开关, 直通防护靠换相"先断后通"
 *          时序(OpenLoop_ESC.c, ≥1个控制周期+2µs栅极保护);
 *          BDTR仍配1µs硬件死区, 为后续改板把CHxN引出来时直接生效
 *
 *          TIM2纯时基15kHz(中心对齐, 无输出脚无OC): 更新中断置TIM2_Flag
 *          作控制节拍(TIM.c FOC_TIM_Init), 机制与旧版完全一致
 */

#include "stm32f10x.h"
#include "pwm.h"

#define PWM_DEADTIME_DTG  72u   /* BDTR DTG=72×13.9ns≈1.0µs(tDTS=1/72MHz,CKD=DIV1):
                                   FD6288传输~200ns+AGM14N10AP栅极~500ns, 1µs留裕量 */

/* PWM初始化: TIM1上桥三路 + 下桥GPIO + TIM2时基 */
void PWM_Init(void)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	TIM_BDTRInitTypeDef TIM_BDTRInitStructure;
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1,ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_GPIOB,ENABLE);

	/* 先配下桥GPIO并拉低(全桥关断安全态), 后开定时器输出, 上电无毛刺 */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13|GPIO_Pin_14|GPIO_Pin_15;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&GPIO_InitStructure);
	GPIO_ResetBits(GPIOB, GPIO_Pin_13|GPIO_Pin_14|GPIO_Pin_15);

	/* 上桥H: PA8/PA9/PA10复用推挽(TIM1_CH1/CH2/CH3, 无重映射) */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8|GPIO_Pin_9|GPIO_Pin_10;
	GPIO_Init(GPIOA,&GPIO_InitStructure);

	/*******时基: 中心对齐模式1(更新事件在计数器峰值), 15kHz*******/
	TIM_TimeBaseStructInit(&TIM_TimeBaseInitStructure);
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;  /* tDTS=13.9ns, DTG=72→1µs */
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_CenterAligned1;
	TIM_TimeBaseInitStructure.TIM_Period = 2400 - 1;     /* 72MHz/(2*2400)=15kHz */
	TIM_TimeBaseInitStructure.TIM_Prescaler = 1 - 1;
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;

	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);   /* TIM2纯时基, 与TIM1无需锁相 */

	/*******上桥输出通道: PWM1模式 + 预装载(CCR在更新事件锁存, 防毛刺)*******/
	TIM_OCStructInit(&TIM_OCInitStructure);               /* CHxN输出保持Disable */
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_Pulse = 0;                   /* 初始0%=上桥全关, 上电不驱动 */

	TIM_OC1Init(TIM1,&TIM_OCInitStructure);              /* CH1=PA8 =C相 */
	TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
	TIM_OC2Init(TIM1,&TIM_OCInitStructure);              /* CH2=PA9 =B相 */
	TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
	TIM_OC3Init(TIM1,&TIM_OCInitStructure);              /* CH3=PA10=A相 */
	TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);

	/* ARR预装载使能: ARR只在更新事件生效(两定时器ARR永不改, 保险起见) */
	TIM_ARRPreloadConfig(TIM1, ENABLE);
	TIM_ARRPreloadConfig(TIM2, ENABLE);

	/*******高级定时器: 1µs硬件死区(为改板CHxN预留) + 主输出MOE使能*******/
	TIM_BDTRStructInit(&TIM_BDTRInitStructure);
	TIM_BDTRInitStructure.TIM_DeadTime = PWM_DEADTIME_DTG;
	TIM_BDTRConfig(TIM1, &TIM_BDTRInitStructure);
	TIM_CtrlPWMOutputs(TIM1, ENABLE);

	TIM_Cmd(TIM1, ENABLE);
	TIM_Cmd(TIM2, ENABLE);   /* TIM2: 无引脚无OC, 只喂更新中断给控制节拍 */
}

/* ---- M1上桥通道写(高电平=上管导通, 0=该相上管关断) ---- */
/* M1 A相上桥H: TIM1 CH3 (PA10) */
void M1_PWM_A(float Compare)
{
	TIM_SetCompare3(TIM1, (uint16_t)Compare);
}

/* M1 B相上桥H: TIM1 CH2 (PA9) */
void M1_PWM_B(float Compare)
{
	TIM_SetCompare2(TIM1, (uint16_t)Compare);
}

/* M1 C相上桥H: TIM1 CH1 (PA8) */
void M1_PWM_C(float Compare)
{
	TIM_SetCompare1(TIM1, (uint16_t)Compare);
}

/* ---- M1下桥电平写(1=下管常通, 0=下管关断): GPIO立即生效 ---- */
/* M1 A相下桥L: PB15 */
void M1_LOW_A(uint8_t On)
{
	On ? GPIO_SetBits(GPIOB, GPIO_Pin_15) : GPIO_ResetBits(GPIOB, GPIO_Pin_15);
}

/* M1 B相下桥L: PB14 */
void M1_LOW_B(uint8_t On)
{
	On ? GPIO_SetBits(GPIOB, GPIO_Pin_14) : GPIO_ResetBits(GPIOB, GPIO_Pin_14);
}

/* M1 C相下桥L: PB13 */
void M1_LOW_C(uint8_t On)
{
	On ? GPIO_SetBits(GPIOB, GPIO_Pin_13) : GPIO_ResetBits(GPIOB, GPIO_Pin_13);
}
