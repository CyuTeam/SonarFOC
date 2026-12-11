/**
 * @file    Serial.c
 * @brief   调试串口模块实现(2026-11-23改版: FOC驱动V2.0板调试口移到PA2/PA3)
 *          USART2 + DMA1_Channel6 接收, IDLE中断检测帧结束
 *          (旧板USART1在PA9/PA10, 新板这两脚已被TIM1上桥PWM占用)
 *          文本命令(帧尾'\n'或'\r'):
 *            'V'+油门\n (-1~+1) → M1_Spd_Cmd   开环油门, 发一次保持(V0停)
 *            'B'+电压V\n → M1_Uq_Cmd  恒压覆盖(B0=回压频曲线; 诊断通道, 上限
 *                                    OL_U_B_MAX不受OL_U_LIMIT钳)
 *            'F'+频率Hz\n (1~400) → M1_Fmax_Cmd 满油门电频率上限(F0=回编译默认)
 *            'D'+爬升率Hz/s\n (1~100) → M1_Df_Cmd 电频率爬升率(D0=回编译默认)
 *            'A'+超前角°\n (0~40) → M1_Adv_Cmd 换相超前角(A0=关;
 *                                    满速生效随频率线性, 电流滞后补偿)
 */

#include "Serial.h"

uint32_t DMA_Rece_Buf1[100] = {0};

/* TX非阻塞发送缓冲 */
static uint8_t *TX_Buf;
static uint16_t TX_Len;
static uint16_t TX_Idx;

void Serial_SendFloatNumber(float FloatNumber,uint8_t Int_Length, uint8_t Float_Length);

/* 串口初始化: USART2, 波特率可配, PA2(TX)/PA3(RX), DMA接收 */
void Serial_Init(uint32_t bound)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	DMA_InitTypeDef DMA_InitStructure;
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);	//设置NVIC中断分组2:2位抢占优先级，2位响应优先级

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2,ENABLE); //使能USART2时钟(APB1)
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE); //使能GPIOA时钟
	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE); //使能DMA传输

	USART_DeInit(USART2);  //复位串口2
	/* USART2_TX PA.2: 复用推挽输出 */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2; //PA.2
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; //复用推挽输出
	GPIO_Init(GPIOA, &GPIO_InitStructure); //初始化PA2

	/* USART2_RX PA.3: 上拉输入 */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;        /* 上拉输入: 断线/对端未上电时保持UART空闲电平(高), 重插即通 */
	GPIO_Init(GPIOA, &GPIO_InitStructure);  //初始化PA3

	/* Usart2 NVIC 配置 */
	NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0 ;//抢占优先级0
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2; //子优先级2
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; //IRQ通道使能
	NVIC_Init(&NVIC_InitStructure); //根据指定的参数初始化VIC寄存器

	/* USART 初始化设置 */
	USART_InitStructure.USART_BaudRate = bound;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl =USART_HardwareFlowControl_None;//无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx; //收发模式

	USART_Init(USART2, &USART_InitStructure);
	USART_ITConfig(USART2, USART_IT_IDLE, ENABLE);//开启空闲中断
	USART_DMACmd(USART2,USART_DMAReq_Rx,ENABLE);   //使能串口2 DMA接收
	USART_Cmd(USART2, ENABLE);                   //使能串口

	/* DMA1通道6: 外设→内存, 字节宽度, 正常模式(串口2RX对应DMA1通道6) */
	DMA_DeInit(DMA1_Channel6);   //将DMA1的通道6寄存器重设为缺省值
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&USART2->DR; //DMA外设usart基地址
	DMA_InitStructure.DMA_MemoryBaseAddr = (u32)DMA_Rece_Buf1;  //DMA内存基地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC; //数据传输方向，从外设读取发送到内存
	DMA_InitStructure.DMA_BufferSize = DMA_Rec_Len1;  //DMA通道的DMA缓存的大小
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable; //外设地址寄存器不变
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable; //内存地址寄存器递增
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; //数据宽度为8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte; //数据宽度为8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;  //工作在正常缓存模式
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium; //DMA通道 x拥有中优先级
	DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;  //DMA通道x没有设置为内存到内存
	DMA_Init(DMA1_Channel6, &DMA_InitStructure); //根据DMA_InitStruct中指定的参数初始化DMA的通道6

	DMA_Cmd(DMA1_Channel6, ENABLE);  //正式驱动DMA传输
}

/* 重新恢复DMA指针: 每次接收完成后重置DMA缓冲区计数 */
void MYDMA1_Enable(DMA_Channel_TypeDef*DMA_CHx)
{
	DMA_Cmd(DMA_CHx, DISABLE );  //关闭USART2 RX DMA1所指示的通道
	DMA_SetCurrDataCounter(DMA_CHx,DMA_Rec_Len1);//DMA通道的DMA缓存的大小
	DMA_Cmd(DMA_CHx, ENABLE );  //打开USART2 RX DMA1所指示的通道
}


/*  串口二中断执行函数   */
int Usart1_Rec_Cnt;
float M1_Uq_Cmd = 0;    /* 'B'命令: 恒压覆盖V(0=无覆盖, 沿用旧变量名) */
float M1_Spd_Cmd = 0;   /* 'V'命令: 开环油门-1~+1(发一次保持, V0停转) */
float M1_Fmax_Cmd = 0;  /* 'F'命令: 满油门电频率Hz(0=用编译默认OL_F_MAX_ELEC) */
float M1_Df_Cmd = 0;    /* 'D'命令: 电频率爬升率Hz/s(0=用编译默认OL_DF_MAX) */
float M1_Adv_Cmd = 0;   /* 'A'命令: 换相超前角°(0=用编译默认OL_ADV_DEG=关) */

char str[16];
char num[12];

/* USART2中断: TXE发送 + IDLE接收文本帧'V/B/F'命令 */
void USART2_IRQHandler(void)                //串口2中断服务程序
{
	/* TXE中断: 逐字节发送, 传完自动关闭 */
	if (USART_GetITStatus(USART2, USART_IT_TXE) != RESET)
	{
		USART_SendData(USART2, TX_Buf[TX_Idx++]);
		if (TX_Idx >= TX_Len)
		{
			USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
		}
	}

	int i = 1;
	int j = 0;
	int start = 0;
	if(USART_GetITStatus(USART2, USART_IT_IDLE) != RESET) //接收中断
	{
		USART_ReceiveData(USART2);//读取数据(清除IDLE标志必须步骤)
		Usart1_Rec_Cnt = DMA_Rec_Len1 - DMA_GetCurrDataCounter(DMA1_Channel6); //算出接本帧数据长度

		/* --- 文本帧处理: 'V'+油门 / 'B'+电压 / 'F'+频率上限, 均以'\n'或'\r'结尾 ---
		   容错: 跳过前导空白, 命令大小写不敏感;
		   空帧(IDLE误触发)静默返回, 不报错 */
			if (Usart1_Rec_Cnt > 0 && Usart1_Rec_Cnt < (int)sizeof(str))
				sprintf(str, "%s", (char *)DMA_Rece_Buf1);
		memset(DMA_Rece_Buf1, 0, Usart1_Rec_Cnt);      //清空
		//***********帧数据处理函数************/
		while (start < Usart1_Rec_Cnt && (str[start] == ' ' || str[start] == '\r' || str[start] == '\n')) start++;
		if (Usart1_Rec_Cnt == 0 || start >= Usart1_Rec_Cnt)
		{
			/* 空帧: 什么都不做 */
		}
		else
		{
			char cmd = str[start];
			char tail = str[Usart1_Rec_Cnt-1];
			if((cmd == 'B' || cmd == 'b' || cmd == 'V' || cmd == 'v' || cmd == 'F' || cmd == 'f' || cmd == 'D' || cmd == 'd' || cmd == 'A' || cmd == 'a') && (tail == '\n' || tail == '\r'))
			{
				float cmd_val;
				i = start + 1;
				if(str[i] != '-')//接受到的数据为正数
				{
					while (str[i] != '\n' && str[i] != '\r' && (isdigit(str[i]) || str[i] == '.') && j < (int)sizeof(num)-1) {num[j++] = str[i++];}
					cmd_val = atof(num);
				}
				else//接收到的数据为负数
				{
					i++;
					while (str[i] != '\n' && str[i] != '\r' && (isdigit(str[i]) || str[i] == '.') && j < (int)sizeof(num)-1) {num[j++] = str[i++];}
					cmd_val = -(atof(num));
				}
				if (cmd == 'B' || cmd == 'b')      M1_Uq_Cmd = cmd_val;    /* 恒压覆盖V(0=回压频曲线) */
				else if (cmd == 'F' || cmd == 'f') M1_Fmax_Cmd = cmd_val;  /* 满油门电频率Hz(0=回编译默认) */
				else if (cmd == 'D' || cmd == 'd') M1_Df_Cmd = cmd_val;    /* 电频率爬升率Hz/s(0=回编译默认) */
				else if (cmd == 'A' || cmd == 'a') M1_Adv_Cmd = cmd_val;  /* 换相超前角°(0=关) */
				else                               M1_Spd_Cmd = cmd_val;   /* 开环油门-1~+1(0=停) */
				Serial_SendString(str);
			}
			else
			{
				Serial_SendString((char *)"Input format error\n");
			}
		}
		USART_ClearITPendingBit(USART2,USART_IT_IDLE);         //清除中断标志
		MYDMA1_Enable(DMA1_Channel6);                  //恢复DMA指针，等待下一次的接收
		Usart1_Rec_Cnt=0;
	}
	memset(str, 0, sizeof(str));      //清空
	memset(num, 0, sizeof(num));      //清空
}

/* 串口发送一个字节(阻塞等待发送完成) */
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART2,Byte);
	while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);//等待数据转运完整，等待标志位值1，没传完数据前都是0。传完后寄存器被清空，当下次执行SendData时，标志位自动清零
}

/* 幂运算: x^y (用于数字拆解) */
uint32_t Serial_Pow(uint32_t x, uint32_t y)
{
	uint32_t Result = 1;
	while(y--)
		{
			Result = Result * x;
		}
		return Result;
}

/* 非阻塞发送: 存入缓冲后立即返回, TXE中断逐字节发送 */
void Serial_SendBuf(uint8_t *buf, uint16_t len)
{
	TX_Buf = buf;
	TX_Len = len;
	TX_Idx = 0;
	USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
}

/* 发送字节数组 */
void Serial_SendArray(uint8_t *Array, uint8_t Length)
{
	uint8_t i;
	for(i = 0; i < Length; i++)
	{
		Serial_SendByte(Array[i]);
	}
}

/* 发送字符串 */
void Serial_SendString(const char* str) {
	while (*str) {
		Serial_SendByte(*str++);
	}
}

/* 发送整数的指定位数(高位补0) */
void Serial_SendNumber(uint32_t Number,uint8_t Length)
{
	uint8_t i;
	for(i = 0 ; i < Length ; i++)
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1)%10 + '0');
	}
}

/* 发送正负浮点数: Int_Length位整数 + "." + Float_Length位小数 + "\n" */
void Serial_SendFloatNumber(float FloatNumber,uint8_t Int_Length, uint8_t Float_Length)
{
	if (FloatNumber > 0 || FloatNumber == 0)
	{
		uint32_t Int_num = (uint32_t)FloatNumber;
		uint32_t Float_num = FloatNumber * Serial_Pow(10,Float_Length);

		for(int i = 0 ; i < Int_Length ; i++)
		{
			Serial_SendByte(Int_num / Serial_Pow(10, Int_Length - i - 1)%10 + '0');
		}
		Serial_SendString(".");
		for(int j = 0 ; j < Float_Length ; j++)
		{
			Serial_SendByte(Float_num / Serial_Pow(10, Float_Length - j - 1)%10 + '0');
		}
	}
	else if(FloatNumber < 0)
	{
		FloatNumber = -FloatNumber;
		uint32_t Int_num = (uint32_t)FloatNumber;
		uint32_t Float_num = FloatNumber * Serial_Pow(10,Float_Length);
		Serial_SendString("-");
		for(int i = 0 ; i < Int_Length ; i++)
		{
			Serial_SendByte(Int_num / Serial_Pow(10, Int_Length - i - 1)%10 + '0');
		}
		Serial_SendString(".");
		for(int j = 0 ; j < Float_Length ; j++)
		{
			Serial_SendByte(Float_num / Serial_Pow(10, Float_Length - j - 1)%10 + '0');
		}
	}
	Serial_SendString("\n");
}

int fputc(int ch, FILE *f)
{
	USART_SendData(USART2, (uint8_t)ch);
	// 等待发送完成
	while(USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET);
	return ch;
}
