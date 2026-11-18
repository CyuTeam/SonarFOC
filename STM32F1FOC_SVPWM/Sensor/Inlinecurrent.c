/**
 * @file    Inlinecurrent.c
 * @brief   相电流采样模块实现 —— ADC1注入组 + 零矢量中心硬件触发
 *          M1相电流Ia/Ib: 通道随板版pwm.h M1_ADC_AB_SWAP(湿端板PA5=IA/PA4=IB, 其余板PA4=IA/PA5=IB)
 *          触发链: TIM2计数器峰值(零矢量中心) → TIM2_TRGO → ADC注入组自动转换
 *          每个PWM周期精确采样一次, 采样点天然远离开关沿, 无开关噪声
 *          支持: ADC零飘校准, 采样电阻+运放增益换算
 */

#include "stm32f10x.h"
#include "Inlinecurrent.h"
#include "pwm.h"

#define _ADC_CONV    ADC_VOLTS_PER_LSB

static float gain_a, gain_b;       /* 电压→电流增益(含反相) */

/* 上次采样值(导出供遥测打印原始counts): 触发超时(护栏触发)时保持,
   避免读数跳零产生假电流尖峰 */
uint16_t ADC_IA_Raw = 2048, ADC_IB_Raw = 2048;

/* 等待注入组转换完成并读取两通道原始值(带超时保护, 正常等待<=3.33µs) */
static void Read_Injected(uint16_t *ch_ia, uint16_t *ch_ib)
{
	uint32_t guard = 2000;   /* 超时护栏: 约>100µs, 防触发丢失时死等 */
	while (ADC_GetFlagStatus(ADC1, ADC_FLAG_JEOC) == RESET)
	{
		if (--guard == 0)   /* 超时: 沿用上次采样值 */
		{
			*ch_ia = ADC_IA_Raw;
			*ch_ib = ADC_IB_Raw;
			return;
		}
	}
	ADC_ClearFlag(ADC1, ADC_FLAG_JEOC);

	*ch_ia = ADC_IA_Raw = ADC_GetInjectedConversionValue(ADC1, ADC_InjectedChannel_1);
	*ch_ib = ADC_IB_Raw = ADC_GetInjectedConversionValue(ADC1, ADC_InjectedChannel_2);
}

/* ADC1注入组初始化: CH4(Ia)/CH5(Ib), TIM2_TRGO触发, 无DMA/无连续模式 */
void AD_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	ADC_InitTypeDef ADC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

	RCC_ADCCLKConfig(RCC_PCLK2_Div6);  /* ADC时钟: 72MHz/6 = 12MHz */

	/* PA4(CH4)/PA5(CH5): M1相电流输入 */
	GPIO_InitStructure.GPIO_Mode =  GPIO_Mode_AIN;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5;
	GPIO_Init(GPIOA,&GPIO_InitStructure);

	/* 规则组占位(单通道, 无触发永不启动), 扫描模式供注入序列使用 */
	ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
	ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
	ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
	ADC_InitStructure.ADC_NbrOfChannel = 1;
	ADC_InitStructure.ADC_ScanConvMode = ENABLE;
	ADC_Init(ADC1,&ADC_InitStructure);
	ADC_RegularChannelConfig(ADC1, ADC_Channel_4, 1, ADC_SampleTime_7Cycles5);

	/* 注入组: 1=Ia, 2=Ib; 通道随板版pwm.h M1_ADC_AB_SWAP(湿端板PA5=IA/PA4=IB,
	   改版板PA4=IA/PA5=IB); 总时长2*(7.5+12.5)=40周期=3.33µs << 零矢量宽度 */
	ADC_InjectedSequencerLengthConfig(ADC1, 2);
#if M1_ADC_AB_SWAP
	ADC_InjectedChannelConfig(ADC1, ADC_Channel_5, 1, ADC_SampleTime_7Cycles5);
	ADC_InjectedChannelConfig(ADC1, ADC_Channel_4, 2, ADC_SampleTime_7Cycles5);
#else
	ADC_InjectedChannelConfig(ADC1, ADC_Channel_4, 1, ADC_SampleTime_7Cycles5);
	ADC_InjectedChannelConfig(ADC1, ADC_Channel_5, 2, ADC_SampleTime_7Cycles5);
#endif
	ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T2_TRGO);
	ADC_ExternalTrigInjectedConvCmd(ADC1, ENABLE);

	ADC_Cmd(ADC1, ENABLE);

	/* ADC校准 */
	ADC_ResetCalibration(ADC1);
	while (ADC_GetResetCalibrationStatus(ADC1) == SET);
	ADC_StartCalibration(ADC1);
	while (ADC_GetCalibrationStatus(ADC1) == SET);
}

/* 零飘检测: 采样1000个PWM周期(约67ms)取平均得到零点偏移, 此时电机未驱动 */
void DriftOffsets(struct Current_Sensor *Sensor)
{
	uint16_t detect_rounds = 1000;
	uint16_t ch_ia = 0, ch_ib = 0;

	Sensor->offset_ia = 0;
	Sensor->offset_ib = 0;

	for(int i = 0; i < detect_rounds; i++)
	{
		Read_Injected(&ch_ia, &ch_ib);
		Sensor->offset_ia += ch_ia*_ADC_CONV;
		Sensor->offset_ib += ch_ib*_ADC_CONV;
	}

	Sensor->offset_ia = Sensor->offset_ia / detect_rounds;
	Sensor->offset_ib = Sensor->offset_ib / detect_rounds;
}

/* 电流传感器初始化: 零飘校准 + 硬件参数设定 */
void CurrSense_Init(struct Current_Sensor *Sensor)
{
	DriftOffsets(Sensor);            /* 先做零飘检测 */

	/* 采样电阻10mΩ × 运放增益50 → 1/(0.01*50) = 2 A/V */
	float shunt_resistor = 0.01f;
	float amp_gain = 50.0f;
	float volts_to_amps = 1.0f / shunt_resistor / amp_gain;

#if M1_ADC_AB_SWAP
	gain_a = volts_to_amps * -1;  /* 湿端板: A路INA240反相(IN+=电机侧)→负增益, B路同相→正增益 */
	gain_b = volts_to_amps;
#else
	gain_a = volts_to_amps ;     /* 反相: 硬件运放反向 */
	gain_b = volts_to_amps * -1;
#endif
}

/* 获取相电流: 读注入组JDR(零矢量中心采样值) → 减零飘 → 乘增益 → Ia, Ib */
void GetPhaseCurrent(struct Current_Sensor *Sensor)
{
	uint16_t ch_ia = 0, ch_ib = 0;

	Read_Injected(&ch_ia, &ch_ib);

	float tran_vol_a = (float)ch_ia*_ADC_CONV;   /* ADC值转电压 */
	float tran_vol_b = (float)ch_ib*_ADC_CONV;

	Sensor->I_a = (tran_vol_a - Sensor->offset_ia)*gain_a; 
	Sensor->I_b = (tran_vol_b - Sensor->offset_ib)*gain_b; 
	Sensor->I_c = -(Sensor->I_a + Sensor->I_b);   /* 星接无中线: 三相之和恒0 */
}
