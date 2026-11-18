/**
 * @file    Inlinecurrent.c
 * @brief   相电流采样模块实现
 *          ADC1 + DMA1_CH1 多通道扫描连续采集
 *          双电机电流通过不同ADC通道分时复用
 *          电机0: PB0(ADC_CH8) Ia, PB1(ADC_CH9) Ib
 *          电机1: PA4(ADC_CH4) Ia, PA5(ADC_CH5) Ib
 *          支持: ADC零飘校准, 采样电阻+运放增益换算
 */

#include "stm32f10x.h"
#include "Serial.h"
#include "Inlinecurrent.h"

uint16_t Samp_volts[4];   /* DMA缓冲: 4通道ADC原始值 */

/* ADC1 + DMA初始化: 4通道扫描(IN8/IN9/IN4/IN5), 连续转换 */
void AD_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	ADC_InitTypeDef ADC_InitStructure;
	DMA_InitTypeDef DMA_InitStruct;

	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

	RCC_ADCCLKConfig(RCC_PCLK2_Div6);  /* ADC时钟: 72MHz/6 = 12MHz */

	/* PB0(IN8)/PB1(IN9): 电机0电流 */
	GPIO_InitStructure.GPIO_Mode =  GPIO_Mode_AIN;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_0;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB,&GPIO_InitStructure);

	/* PA4(IN4)/PA5(IN5): 电机1电流 */
	GPIO_InitStructure.GPIO_Mode =  GPIO_Mode_AIN;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA,&GPIO_InitStructure);

	/* 扫描顺序: CH8 -> CH9 -> CH4 -> CH5 */
	ADC_RegularChannelConfig(ADC1, ADC_Channel_8, 1, ADC_SampleTime_7Cycles5);
	ADC_RegularChannelConfig(ADC1, ADC_Channel_9, 2, ADC_SampleTime_7Cycles5);
	ADC_RegularChannelConfig(ADC1, ADC_Channel_4, 3, ADC_SampleTime_7Cycles5);
	ADC_RegularChannelConfig(ADC1, ADC_Channel_5, 4, ADC_SampleTime_7Cycles5);

	ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;       /* 连续转换模式 */
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;   /* 右对齐 */
	ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
	ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;       /* 独立模式 */
	ADC_InitStructure.ADC_NbrOfChannel = 4;                  /* 4个通道 */
	ADC_InitStructure.ADC_ScanConvMode = ENABLE;             /* 扫描模式 */
	ADC_Init(ADC1,&ADC_InitStructure);

	/* DMA1_CH1: ADC->Samp_volts, 半字宽度, 循环模式 */
	DMA_InitStruct.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
	DMA_InitStruct.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
	DMA_InitStruct.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	DMA_InitStruct.DMA_MemoryBaseAddr = (uint32_t)Samp_volts;
	DMA_InitStruct.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
	DMA_InitStruct.DMA_MemoryInc = DMA_MemoryInc_Enable;
	DMA_InitStruct.DMA_DIR = DMA_DIR_PeripheralSRC;
	DMA_InitStruct.DMA_BufferSize = 4;
	DMA_InitStruct.DMA_Mode = DMA_Mode_Circular;
	DMA_InitStruct.DMA_M2M = DMA_M2M_Disable;
	DMA_InitStruct.DMA_Priority = DMA_Priority_Medium;
	DMA_Init(DMA1_Channel1,&DMA_InitStruct);

	DMA_Cmd(DMA1_Channel1,ENABLE);
	ADC_DMACmd(ADC1, ENABLE);
	ADC_Cmd(ADC1, ENABLE);

	/* ADC校准 */
	ADC_ResetCalibration(ADC1);
	while (ADC_GetResetCalibrationStatus(ADC1) == SET);
	ADC_StartCalibration(ADC1);
	while (ADC_GetCalibrationStatus(ADC1) == SET);

	ADC_SoftwareStartConvCmd(ADC1, ENABLE);
}

#define _ADC_CONV    0.00080586f   /* ADC电压转换系数: 3.3V/4096 */

float _shunt_resistor = 0;         /* 采样电阻值(欧姆) */
float amp_gain = 0;                /* 运放增益 */
float vlots_to_amps = 0;           /* 电压→电流系数: 1/(R*Gain) */
float gain_a, gain_b, gain_c;

int A, B;  /* 当前传感器对应的ADC通道索引 */

/* 根据电机编号选择对应的ADC通道 */
void Set_Cur_Sensor(int Mot_num)
{
	if(Mot_num == 0)
	{
		A = 0;  /* CH8 */
		B = 1;  /* CH9 */
	}
	else if(Mot_num == 1)
	{
		A = 2;  /* CH4 */
		B = 3;  /* CH5 */
	}
}

/* 零飘检测: 采样1000次取平均得到零点偏移 */
void DriftOffsets(struct Current_Sensor *Sensor)
{
	uint16_t detect_rounds = 1000;
	for(int i = 0; i < detect_rounds; i++)
	{
		Sensor->offset_ia += Samp_volts[A]*_ADC_CONV;
		Sensor->offset_ib += Samp_volts[B]*_ADC_CONV;
	}

	Sensor->offset_ia = Sensor->offset_ia / detect_rounds;
	Sensor->offset_ib = Sensor->offset_ib / detect_rounds;
}

/* 电流传感器初始化: 零飘校准 + 硬件参数设定 */
void CurrSense_Init(struct Current_Sensor *Sensor)
{
	Set_Cur_Sensor(Sensor->Sen_Num);
	DriftOffsets(Sensor);            /* 先做零飘检测 */

	_shunt_resistor = 0.01;          /* 10mΩ采样电阻 */
	amp_gain = 50;                   /* 运放50倍增益 */

	vlots_to_amps = 1.0f / _shunt_resistor / amp_gain;  /* 1/(0.01*50) = 2 A/V */

	gain_a = vlots_to_amps * -1;     /* 反相: 硬件运放反向 */
	gain_b = vlots_to_amps * -1;
	gain_c = vlots_to_amps;
}

/* 获取相电流: 读取ADC → 减零飘 → 乘增益系数 → Ia, Ib */
void GetPhaseCurrent(struct Current_Sensor *Sensor)
{
	Set_Cur_Sensor(Sensor->Sen_Num);
	float tran_vol_a = (float)Samp_volts[A]*_ADC_CONV;  /* ADC值转电压 */
	float tran_vol_b = (float)Samp_volts[B]*_ADC_CONV;

	Sensor->I_a = (tran_vol_a - Sensor->offset_ia)*gain_a;  /* (电压-零飘)*增益 = 电流 */
	Sensor->I_b = (tran_vol_b - Sensor->offset_ib)*gain_b;
}
