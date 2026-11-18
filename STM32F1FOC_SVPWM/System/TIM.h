#ifndef __TIM_H
#define __TIM_H

#include "stm32f10x.h"

extern volatile uint8_t TIM2_Flag;

void FOC_TIM_Init(void);

#endif
