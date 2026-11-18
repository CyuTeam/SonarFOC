#include "TIM.h"
#include "Protocol.h"

volatile uint8_t TIM2_Flag = 0;

/**
 * @brief  FOC控制定时器初始化，使能TIM2更新中断 (15kHz)
 * @note   依赖PWM_Init()先初始化TIM2 (中心对齐模式1, ARR=2399, 15kHz)
 *         中心对齐模式下更新事件在计数器峰值=零矢量中心,
 *         与ADC注入组触发(TIM2_TRGO)严格同瞬间
 *         ISR仅置标志位，实际FOC计算在main循环执行
 */
void FOC_TIM_Init(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;

	TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

	NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

/**
 * @brief  TIM2更新中断服务函数 (15kHz)
 *         轻量级: 仅置标志位，通知main循环执行FOC
 */
void TIM2_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
	{
		TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
		TIM2_Flag = 1;   /* 仅置标志位: FOC计算与数据发送都在main循环执行,
		                    避免与主循环Serial_SendBuf的TX状态机竞争发出坏帧 */
	}
}
