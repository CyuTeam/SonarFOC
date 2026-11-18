#ifndef __SERIAL_H
#define __SERIAL_H

#include "stm32f10x.h"
#include <string.h> 
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h> // ÓÃÓÚ isdigit º¯Êý
#define DMA_Rec_Len1 100 
extern char Serial_RxPacket[];


void Serial_Init(u32 bound);
void MYDMA1_Enable(DMA_Channel_TypeDef*DMA_CHx);
void Serial_SendString(const char* str);
void Serial_SendByte(uint8_t Byte);


#endif
