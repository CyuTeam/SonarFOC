#include "stm32f10x.h"              

void PWM_Init(void)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	
	/*******ѡ����/��ʱ��Դ********/
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2|RCC_APB1Periph_TIM3,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	/* TIM3_CH1(PA6) B / TIM3_CH2(PA7) A / TIM2_CH4(PA3) C, no remap */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3|GPIO_Pin_6|GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);
  /*********************************/
	
	/*******ѡ���ڲ�ʱ��********/
	TIM_InternalClockConfig(TIM2);
	TIM_InternalClockConfig(TIM3);
	
	/*******ʱ����Ԫ����********/
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 4500 - 1;
	TIM_TimeBaseInitStructure.TIM_Prescaler = 1 - 1;
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);	//same config -> both 15kHz
	
	TIM_OCStructInit(&TIM_OCInitStructure);
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_Pulse = 0;
	TIM_OC1Init(TIM3,&TIM_OCInitStructure);	//B phase PA6
	TIM_OC2Init(TIM3,&TIM_OCInitStructure);	//A phase PA7
	TIM_OC4Init(TIM2,&TIM_OCInitStructure);	//C phase PA3
	
	TIM_Cmd(TIM2, ENABLE);
	TIM_Cmd(TIM3, ENABLE);

	//reset both counters so the 3 phases start the PWM period together
	TIM2->CNT = 0;
	TIM3->CNT = 0;

}

void PWM_Channel1(float Compare)
{
	TIM_SetCompare2(TIM3, Compare);
}

void PWM_Channel2(float Compare)
{
	TIM_SetCompare1(TIM3, Compare);
}

void PWM_Channel3(float Compare)
{
	TIM_SetCompare4(TIM2, Compare);
}








