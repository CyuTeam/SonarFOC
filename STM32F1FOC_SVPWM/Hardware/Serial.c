/**
 * @file    Serial.c
 * @brief   串口通信模块实现 —— 双串口分线(2026-11-05湿端板形态)
 *          USART1(PA9/PA10)=调试口: DMA1_CH5接收+IDLE帧, 文本命令'B/V/F'+CSV遥测
 *          USART3(PB10/PB11)=声呐RS485链路: DMA1_CH3接收+IDLE帧, 32字节定长二进制帧;
 *          PB9=DE+RE#并接方向控制(高=发送态), 应答TC后排空移位寄存器再回接收态
 */

#include "Serial.h"
#include "mechzero.h"   /* M1_MechZero零位+M1_MechZero_Req zp请求(声呐角度相对化/标定) */

uint32_t DMA_Rece_Buf1[100] = {0};

/* 丢控保护计数器: TIM2主循环递增, 串口ISR归零 */
volatile uint16_t Serial_Timeout_Cnt = 0;
volatile uint16_t Serial_RX_Lines = 0;   /* 收到的非空行计数(12-14): gt运行期间任意行=用户中止请求 */

/* TX非阻塞发送缓冲 */
static uint8_t *TX_Buf;
static uint16_t TX_Len;
static uint16_t TX_Idx;

void Serial_SendFloatNumber(float FloatNumber,uint8_t Int_Length, uint8_t Float_Length);
void Serial_SendNumber(uint32_t Number, uint8_t Length);   /* 定义在本文件后部, ISR里要用 */

extern uint8_t M1_Fric_En;   /* 摩擦包总开关, 定义在DFOC.c; 文本命令'F1/F0'切换(回退对照测试, 2026-11-14) */
extern uint8_t M1_FF_Ang_En;   /* 角度纹波前馈总开关, 定义在DFOC.c; 文本命令'W1/W0'切换(对照测试, 2026-12-16) */
extern volatile uint8_t M1_Fric_ID_Req;   /* fi开环摩擦自辨识请求, 定义在DFOC.c(2026-11-24), M1_Fric_ID_Service消费 */
extern volatile uint8_t M1_Gain_Req;      /* 增益入库请求(gainstore.c, 2026-11-27): 'gs'=1/'gc'=2/'gv'=3, GainStore_Service消费 */
extern volatile uint8_t M1_Gain_Tune_Req; /* 自动整定请求(gainstore.c): 'gt'置1, GainTune_Service消费(~3-8min) */

/* 串口初始化: USART1, 波特率可配, PA9(TX)/PA10(RX), DMA接收 */
void Serial_Init(uint32_t bound)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	DMA_InitTypeDef DMA_InitStructure;
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);	//设置NVIC中断分组2:2位抢占优先级，2位响应优先级

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1|RCC_APB2Periph_GPIOA|RCC_APB2Periph_AFIO,ENABLE); //使能USART1，GPIOA时钟
	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE); //使能DMA传输

	USART_DeInit(USART1);  //复位串口1
	/* USART1_TX PA.9: 复用推挽输出 */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9; //PA.9
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; //复用推挽输出
	GPIO_Init(GPIOA, &GPIO_InitStructure); //初始化PA9

	/* USART1_RX PA.10: 浮空输入 */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;        /* 上拉输入: 断线/对端未上电时保持UART空闲电平(高), 重插即通 */
	GPIO_Init(GPIOA, &GPIO_InitStructure);  //初始化PA10

	/* Usart1 NVIC 配置 */
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0 ;//抢占优先级1
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2; //子优先级1
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; //IRQ通道使能
	NVIC_Init(&NVIC_InitStructure); //根据指定的参数初始化VIC寄存器

	/* USART 初始化设置 */
	USART_InitStructure.USART_BaudRate = bound;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl =USART_HardwareFlowControl_None;//无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx; //收发模式

	USART_Init(USART1, &USART_InitStructure); //初始化串口
	USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);//开启空闲中断
	USART_DMACmd(USART1,USART_DMAReq_Rx,ENABLE);   //使能串口1 DMA接收
	USART_Cmd(USART1, ENABLE);                   //使能串口

	/* DMA1通道5: 外设→内存, 字节宽度, 正常模式 */
	DMA_DeInit(DMA1_Channel5);   //将DMA1的通道5寄存器重设为缺省值  串口1对应的是DMA通道5
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&USART1->DR; //DMA外设usart基地址
	DMA_InitStructure.DMA_MemoryBaseAddr = (u32)DMA_Rece_Buf1;  //DMA内存基地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;  //数据传输方向，从外设读取发送到内存
	DMA_InitStructure.DMA_BufferSize = DMA_Rec_Len1;  //DMA通道的DMA缓存的大小
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable; //外设地址寄存器不变
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;  //内存地址寄存器递增
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; //数据宽度为8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte; //数据宽度为8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;  //工作在正常缓存模式
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium; //DMA通道 x拥有中优先级
	DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;  //DMA通道x没有设置为内存到内存传输
	DMA_Init(DMA1_Channel5, &DMA_InitStructure);  //根据DMA_InitStruct中指定的参数初始化DMA的通道

	DMA_Cmd(DMA1_Channel5, ENABLE);  //正式驱动DMA传输
}

/* 重新恢复DMA指针: 每次接收完成后重置DMA缓冲区计数 */
void MYDMA1_Enable(DMA_Channel_TypeDef*DMA_CHx)
{
	DMA_Cmd(DMA_CHx, DISABLE );  //关闭USART1 TX DMA1所指示的通道
	DMA_SetCurrDataCounter(DMA_CHx,DMA_Rec_Len1);//DMA通道的DMA缓存的大小
	DMA_Cmd(DMA_CHx, ENABLE);  //打开USART1 TX DMA1所指示的通道
}


/*  串口一中断执行函数   */
int Usart1_Rec_Cnt;
float M1_Uq_Cmd = 0; /* 串口接收的M1目标Iq电流(A, 默认0=上电静止; 沿用旧变量名) */
float M1_Spd_Cmd = 0; /* 串口接收的M1目标转速(rpm, 默认0=上电静止; 正=机械count增方向) */
volatile uint8_t M1_OL_Cmd = 0;   /* 12-14: V命令值21=开环转请求(与485速度值21同语义; MODE3旁路双环) */

/* ---- 环扫声呐干湿端链路: 32字节定长帧, 多字节字段按小端, 干端0x01<->湿端本机0x02 ---- */
volatile uint8_t  Sonar_Link_Alive = 0;
volatile uint8_t  Sonar_Mode = 0;
volatile uint16_t Sonar_TargetCnt = 0;
volatile int16_t  Sonar_SpdCmd = 0;
volatile uint16_t Sonar_Link_Tick = 0;

extern uint16_t M1_count;             /* AS5600原始count(AS5600.c定义) */

/* ---- 声呐RS485链路收发状态(USART3) ---- */
static uint8_t  Sonar_RX_Buf[DMA_Rec_Len1];
static uint8_t  Sonar_TX_Buf[32];
static volatile uint16_t Sonar_TX_Idx;
static volatile uint16_t Sonar_TX_Len;
volatile uint8_t Sonar_TX_Done = 1;   /* 1=上帧已发完(TC中断置位,初值1允许首发; SendReply清0).
   注: 不能直接查SR.TC——TC中断的ClearITPendingBit会清掉TC且无新发送不复置(2026-11-06八踩坑) */

/* 诊断计数(SONAR_DEBUG_ECHO) */
volatile uint16_t Dbg_Sonar_Bursts = 0;
volatile uint16_t Dbg_Sonar_LastCnt = 0;
volatile uint8_t  Dbg_Sonar_LastB0 = 0;
volatile uint16_t Dbg_Sonar_FE = 0;
volatile uint16_t Dbg_Sonar_ORE = 0;

static void Sonar_HandleFrame(const uint8_t *f);   /* 定义在本文件后部 */
void Sonar_SendReply(const uint8_t *r, uint16_t len);

/* 声呐链路初始化: USART3(PB10=TX→DI, PB11=RX←RO) + DMA1_CH3接收 + PB9方向控制
   (PB9=DE+RE#并接, 高=发送态, 默认低=接收; RS485半双工, 发送期本机收不到总线数据) */
void Sonar_Link_Init(uint32_t bound)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	DMA_InitTypeDef DMA_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

	/* PB9: DE/RE#方向控制, 默认低=接收态 */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
#if SONAR_DEBUG_SELF
	GPIO_SetBits(GPIOB, GPIO_Pin_9);   /* 自环诊断: DE常高→RO三态→PB11可自由注入/短接 */
#else
	GPIO_ResetBits(GPIOB, GPIO_Pin_9);
#endif

	/* PB10=USART3_TX复用推挽; PB11=USART3_RX上拉输入(断线保持空闲电平) */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	USART_InitStructure.USART_BaudRate = bound;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(USART3, &USART_InitStructure);
	/* 2026-11-06平反+定案: 库USART_Init无罪(标准算法, 对USART3用PCLK1=36M算出BRR=0x138=115200);
	   11-05的"PCLK2 bug"系芯片损坏症状误诊, 当时的直写"修复"公式×16乘反(正确BRR=fclk/baud=312.5→0x138,
	   错写成fclk×16/baud=5000)→USART3实跑7200bps污染之后所有测试(旧板示波器实测7K锤死)。
	   现删除直写回库值, 勿再画蛇添足 */
	USART_ITConfig(USART3, USART_IT_IDLE, ENABLE);
	USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);
	USART_Cmd(USART3, ENABLE);
	/* DMA1通道3=USART3_RX: 外设→内存, 正常模式(与USART1的通道5同构) */
	DMA_DeInit(DMA1_Channel3);
	DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&USART3->DR;
	DMA_InitStructure.DMA_MemoryBaseAddr = (u32)Sonar_RX_Buf;
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
	DMA_InitStructure.DMA_BufferSize = DMA_Rec_Len1;
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
	DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;
	DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
	DMA_Init(DMA1_Channel3, &DMA_InitStructure);
	DMA_Cmd(DMA1_Channel3, ENABLE);
}

/* 声呐应答发送(非阻塞): 拉DE→TXE中断逐字节→TC(停止位移完)→撤DE回接收态;
   32字节@115200≈2.8ms全中断驱动, 控制环不受影响; 发送期RE#禁收无自回环 */
void Sonar_SendReply(const uint8_t *r, uint16_t len)
{
	uint16_t i;
	if (len == 0) return;               /* 空簇不发送(诊断护栏) */
	for (i = 0; i < len && i < sizeof(Sonar_TX_Buf); i++)  
	{
		Sonar_TX_Buf[i] = r[i];
	}
	Sonar_TX_Idx = 0;
	Sonar_TX_Len = i;
	Sonar_TX_Done = 0;                  /* 发送中(TC中断发完置回1) */
	GPIO_SetBits(GPIOB, GPIO_Pin_9);
	USART_SendData(USART3, Sonar_TX_Buf[Sonar_TX_Idx++]);   /* 首字节直发,后续TXE接力 */
	USART_ITConfig(USART3, USART_IT_TXE, ENABLE);
}

/* USART3中断: 声呐链路收(IDLE+DMA计数)发(TXE/TC接力, TC后撤DE) */
void USART3_IRQHandler(void)
{
	/* TC: 最后一字节停止位已离开移位寄存器 → 撤DE回接收态 */
	if (USART_GetITStatus(USART3, USART_IT_TC) != RESET)
	{
		USART_ITConfig(USART3, USART_IT_TC, DISABLE);
		USART_ClearITPendingBit(USART3, USART_IT_TC);
		Sonar_TX_Done = 1;               /* 帧已完全发出(连续发送测试的门控标志) */
#if !SONAR_DEBUG_SELF
		GPIO_ResetBits(GPIOB, GPIO_Pin_9);
#endif
	}

	/* TXE: 应答帧逐字节发送, 发完转等TC */
	if (USART_GetITStatus(USART3, USART_IT_TXE) != RESET)
	{
		if (Sonar_TX_Idx < Sonar_TX_Len)
			USART_SendData(USART3, Sonar_TX_Buf[Sonar_TX_Idx++]);
		else
		{
			USART_ITConfig(USART3, USART_IT_TXE, DISABLE);
			USART_ITConfig(USART3, USART_IT_TC, ENABLE);   /* 最后字节刚入移位器,TC=0,不会误触发 */
		}
	}

	/* IDLE: 一帧收完 → 长度+帧头帧尾+收发ID校验 → 解析(判据与单线版一致) */
	if (USART_GetITStatus(USART3, USART_IT_IDLE) != RESET)
	{
		int cnt;
		USART_ReceiveData(USART3);
		if (USART_GetFlagStatus(USART3, USART_FLAG_ORE) != RESET)
		{
			USART_ReceiveData(USART3);   /* F1清ORE=读SR后再读DR */
			Dbg_Sonar_ORE++;
		}
		if (USART_GetFlagStatus(USART3, USART_FLAG_FE) != RESET)
			Dbg_Sonar_FE++;
		cnt = DMA_Rec_Len1 - DMA_GetCurrDataCounter(DMA1_Channel3);
		Dbg_Sonar_Bursts++;
		Dbg_Sonar_LastCnt = cnt;
		Dbg_Sonar_LastB0 = Sonar_RX_Buf[0];
#if SONAR_DEBUG_ECHO
		/* 诊断hexdump(2026-11-06四): USART3实际收到的整簇全部字节原样打到USART1(含A5),
		   行格式"#rx[cnt] B0 B1 .. |fe= ore=", 阻塞逐字节(满簇100B时≈27ms, TIM2优先级0不受影响);
		   判读: 全对帧=A5 01 02 .. 5A; 间歇性好帧=接触不良指纹; 恒垃圾字节=线断/共地/外设层问题.
		   阻塞回发PB10已撤(聚焦接收取证) */
		{
			static const char hexd[] = "0123456789ABCDEF";
			char h2[4];
			uint16_t k;
			h2[0] = ' ';
			h2[3] = '\0';
			Serial_SendString("#rx[");
			Serial_SendNumber((uint32_t)cnt, 3);
			Serial_SendString("]");
			for (k = 0; k < (uint16_t)cnt && k < DMA_Rec_Len1; k++)
			{
				h2[1] = hexd[Sonar_RX_Buf[k] >> 4];
				h2[2] = hexd[Sonar_RX_Buf[k] & 0x0F];
				Serial_SendString(h2);
			}
			Serial_SendString(" |fe=");
			Serial_SendNumber(Dbg_Sonar_FE, 4);
			Serial_SendString(" ore=");
			Serial_SendNumber(Dbg_Sonar_ORE, 4);
			Serial_SendString("\n");
		}
#endif
#if SONAR_DEBUG_ECHO && !SONAR_DEBUG_SELF
		/* 原样回发(2026-11-06五回环测): 收到什么原样吐回PB10——中断式(hexdump阻塞打印完成后才启动,
		   PB10无断帧); 电脑直连TX→PB11/RX→PB10/共地, 串口助手HEX收区所见即USART3收发全链证据 */
		Sonar_SendReply(Sonar_RX_Buf, (cnt <= 32) ? cnt : 32);
#endif
		if (cnt == 32)
		{
			if (Sonar_RX_Buf[0] == 0xA5 && Sonar_RX_Buf[31] == 0x5A
			    && Sonar_RX_Buf[1] == 0x01 && Sonar_RX_Buf[2] == 0x02)
				Sonar_HandleFrame(Sonar_RX_Buf);
		}
		DMA_Cmd(DMA1_Channel3, DISABLE);
		DMA_SetCurrDataCounter(DMA1_Channel3, DMA_Rec_Len1);
		DMA_Cmd(DMA1_Channel3, ENABLE);
		USART_ClearITPendingBit(USART3, USART_IT_IDLE);
	}
}


/* 声呐帧处理: 已过帧头/帧尾/收发ID校验的32字节帧 → 应用命令 → 按协议应答 */
static void Sonar_HandleFrame(const uint8_t *f)
{
	static uint8_t r[32];
	uint8_t type = f[3];
	uint16_t i;

	if (type == 0x00)                  /* 下行控制: 停转/固定位置/固定速度 */
	{
		uint16_t mode = f[8] | ((uint16_t)f[9] << 8);
		uint16_t ang  = f[10] | ((uint16_t)f[11] << 8);
		uint16_t rpm  = f[12] | ((uint16_t)f[13] << 8);
		uint16_t dir  = f[14] | ((uint16_t)f[15] << 8);

		Sonar_Mode = (mode == 1 || mode == 2) ? (uint8_t)mode : 0;
		/* 干端发的是相对零位角(0~4095=0~360deg): +机械零位转回绝对count进位置环;
		   &0xFFF兜住脏值。未标定zero=0时原样透传(与旧固件兼容) */
		Sonar_TargetCnt = (uint16_t)((ang + M1_MechZero) & 0x0FFF);
		/* 12-14速度值语义(用户定案): 0=停转, 1~20=对应rpm, 21=开环转(Sonar_Mode=3:
		   MODE3旁路双环矢量直出, MODE4姿势), 带外>21钳回顶档20; dir对21同样生效 */
		if (Sonar_Mode == 2)
		{
			if (rpm == 21)     Sonar_Mode = 3;
			else if (rpm > 21) rpm = 20;
		}
		Sonar_SpdCmd = (Sonar_Mode >= 2) ? ((dir == 1) ? -(int16_t)rpm : (int16_t)rpm) : 0;
	}
	else if (type == 0x01)             /* 下行回读: 请求字须为0x0001 */
	{
		uint16_t req = f[8] | ((uint16_t)f[9] << 8);
		if (req != 0x0001) return;
	}
	else return;

	Sonar_Link_Tick = 0;
	Sonar_Link_Alive = 1;

	for (i = 0; i < 32; i++) r[i] = 0;
	r[0] = 0xA5; r[1] = 0x02; r[2] = 0x01; r[3] = type;
	for (i = 4; i <= 7; i++) r[i] = f[i];              /* 帧号原样回显 */
	if (type == 0x00)
	{
		for (i = 8; i <= 15; i++) r[i] = f[i];          /* 控制字段回显 */
	}
	else
	{
		/* 回读应答=以机械零位为基准的相对角(count-zero)mod4096;
		   !!必须显式&0x0FFF: uint16减法是mod65536回绕不是mod4096!!
		   未标定zero=0时=裸count, 与旧固件逐字节兼容 */
		uint16_t rel = (uint16_t)(((int)M1_count - (int)M1_MechZero) & 0x0FFF);
		r[8] = (uint8_t)(rel & 0xFF);
		r[9] = (uint8_t)(rel >> 8);
	}
	r[31] = 0x5A;
	Sonar_SendReply(r, 32);
}
char str[16];
char num[12];

/* USART1中断(调试口): TXE发送 + IDLE接收文本帧'B±电流\n'/'V±转速\n'/'F±摩擦包开关\n';
   声呐帧已移USART3, 本口纯文本(不再按Sonar_Link_Alive静默——两线物理分离) */
void USART1_IRQHandler(void)                //串口1中断服务程序
{
	/* TXE中断: 逐字节发送, 发完自动关闭 */
	if (USART_GetITStatus(USART1, USART_IT_TXE) != RESET)
	{
		USART_SendData(USART1, TX_Buf[TX_Idx++]);
		if (TX_Idx >= TX_Len)
		{
			USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
		}
	}

	int i = 1;
	int j = 0;
	int start = 0;
	if(USART_GetITStatus(USART1, USART_IT_IDLE) != RESET) //接收中断
	{
		USART_ReceiveData(USART1);//读取数据(清除IDLE标志必须步骤)
		Usart1_Rec_Cnt = DMA_Rec_Len1 - DMA_GetCurrDataCounter(DMA1_Channel5); //算出接本帧数据长度

			Serial_Timeout_Cnt = 0;  /* 收到数据, 清零丢控计数器 */

		/* --- 文本帧处理: 'B'+电流(A)+'\n' / 'V'+转速(rpm)+'\n' ---
		   容错: 跳过前导空白, 帧尾'\n'或'\r'均可, 命令大小写不敏感;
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
			Serial_RX_Lines++;             /* 12-14: gt阻塞期间任意非空行=中止信号(含再发gt) */
			char tail = str[Usart1_Rec_Cnt-1];
			if((cmd == 'z' || cmd == 'Z')
			   && (start + 1 < Usart1_Rec_Cnt)          /* str为16B缓冲, 越界保护 */
			   && (str[start+1] == 'p' || str[start+1] == 'P')
			   && (tail == '\n' || tail == '\r'))
			{
				/* zp: 机械朝向零位标定+入库。只置标志——采样~1s阻塞+页擦20~40ms
				   取指停摆, 必须主循环上下文做; MechZero_Service(主循环)消费:
				   CCR归零制动→静止校验→采样均值→写末页Flash */
				M1_MechZero_Req = 1;
				Serial_SendFrameISR("# zp: queued, hold probe still\n");
			}
			else if((cmd == 'f' || cmd == 'F')
				&& (start + 1 < Usart1_Rec_Cnt)
				&& (str[start+1] == 'i' || str[start+1] == 'I')
				&& (tail == '\n' || tail == '\r'))
			{
				/* fi: 开环摩擦自辨识(2026-11-24)。判稳学习门在黏滑态永不满足(匀速是
				   学习的产出而非前提, 升速也救不了), 本命令即装即用填表: 相量开环
				   恒流拖动+转子系Iq直读摩擦, 4档(5/10/15/20rpm)×双向~15s, 末尾短路
				   制动。只置标志——整段阻塞必须主循环上下文做, M1_Fric_ID_Service
				   (MODE3主循环)消费; 'F0\n'纯数字帧不受本分支影响(须在前) */
				M1_Fric_ID_Req = 1;
				Serial_SendFrameISR("# fi: queued, ~15s sweep 5/10/15/20rpm both ways\n");
			}
			else if((cmd == 'g' || cmd == 'G')
				&& (start + 1 < Usart1_Rec_Cnt)
				&& (tail == '\n' || tail == '\r'))
			{
				/* gs/gc/gv: 速度环增益Flash入库/清除/查看(2026-11-27)。只置标志——
				   gs/gc要短路制动+页擦(取指停摆20~40ms), 必须主循环上下文做,
				   GainStore_Service(MODE3主循环)消费。gs存的是调试器实时调好的
				   M1_SPD_PI.Kp/Ki+M1_SPD_FF活值(不是main.c的种子常数);
				   gv只回显, 由服务打印(此处不抢发免两行) */
				char sub = (char)(str[start+1] | 0x20);   /* ASCII小写化, 大小写不敏感 */
				if (sub == 's')
				{
					M1_Gain_Req = 1;
					Serial_SendFrameISR("# gs: queued, save live Kp/Ki/FF (~0.4s, motor brakes)\n");
				}
				else if (sub == 'c')
				{
					M1_Gain_Req = 2;
					Serial_SendFrameISR("# gc: queued, erase record (code defaults on next boot)\n");
				}
				else if (sub == 'v')
				{
					M1_Gain_Req = 3;
				}
				else if (sub == 't')
				{
					/* gt: 自动整定(2026-11-27, 手调规程程序化): Kp=Ki=0起步→Kp阶梯
					   扫到圈数不停→Ki=Kp×3直算(12-12五修跳过扫描, GT_KI_CALC=0
					   回退双门扫描)→阶段3阶跃体检精调(2026-11-30: 10→15→10rpm测
					   超调/稳态误差, 保守修调Ki+Kp×1.35边际试探)→自动入库(含电零位)。
					   只置标志——整段阻塞~2-6min(回退扫描~4-20min)必须主循环上下文做,
					   GainTune_Service(MODE3主循环)消费; 期间电机反复正转+制动, 勿中途断电 */
					M1_Gain_Tune_Req = 1;
					Serial_SendFrameISR("# gt: queued, Kp(10turns)+Ki calc+silky-raise+step-verify, ~2-7min\n");
				}
				else
				{
					Serial_SendFrameISR("Input format error\n");
				}
			}
			else if((cmd == 'B' || cmd == 'b' || cmd == 'V' || cmd == 'v' || cmd == 'F' || cmd == 'f' || cmd == 'W' || cmd == 'w') && (tail == '\n' || tail == '\r'))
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
				if (cmd == 'F' || cmd == 'f')
				{
					/* 摩擦包开关(回退对照测试): F1=恢复学习+查表+kick(默认), F0=回退
					   2026-11-11前原版(常数FF+无kick); 只发状态行不回显原帧——
					   TX缓冲单帧, 连发两次会覆盖丢帧 */
					M1_Fric_En = (cmd_val >= 0.5f) ? 1 : 0;
					Serial_SendFrameISR(M1_Fric_En ? "# fric=1 learn+kick ON\n"
					                               : "# fric=0 ROLLBACK const-FF no-kick\n");
				}
				else if (cmd == 'W' || cmd == 'w')
				{   /* W1/W0: 角度纹波前馈表开关(2026-12-16): W1=按角度128bin表
				       自学习+应用(opt-in, 12-16台架后默认W0——反应型学习在黏滑
				       边缘放大抽动, 待gt重整定后按数据再议); W0=学习冻结+应用旁路
				       (表保留RAM)=纯PI+FF; 同F只发状态行不回显原帧(防TX覆盖) */
					M1_FF_Ang_En = (cmd_val >= 0.5f) ? 1 : 0;
					Serial_SendFrameISR(M1_FF_Ang_En ? "# angff=1 ripple-table ON\n"
					                                 : "# angff=0 ROLLBACK pure-PI+FF\n");
				}
				else
				{
					if (cmd == 'B' || cmd == 'b') M1_Uq_Cmd = cmd_val;    /* 电流模式: 目标Iq(A) */
					else
					{   /* 速度模式: 12-14值语义与485速度值一致(用户定案)——0=停转,
					       1~20=对应rpm, 21=开环转(M1_OL_Cmd→MODE3旁路双环矢量直出,
					       V-21反向), |>21|钳回±20保号 */
						if (cmd_val > 21.0f)       cmd_val = 20.0f;
						else if (cmd_val < -21.0f) cmd_val = -20.0f;
						M1_OL_Cmd  = (cmd_val > 20.5f || cmd_val < -20.5f) ? 1 : 0;
						M1_Spd_Cmd = cmd_val;
					}
					Serial_SendFrameISR(str);   /* 命令回显(收到的原始文本帧化) */
				}
			}
			else
			{
					Serial_SendFrameISR("Input format error\n");
			}
		}
		USART_ClearITPendingBit(USART1,USART_IT_IDLE);         //清除中断标志
		MYDMA1_Enable(DMA1_Channel5);                  //恢复DMA指针，等待下一次的接收
		Usart1_Rec_Cnt=0;
	}
	memset(str, 0, sizeof(str));      //清空
	memset(num, 0, sizeof(num));      //清空
}

/* 串口发送一个字节(阻塞等待发送完成) */
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1,Byte);
	while(USART_GetFlagStatus(USART1,USART_FLAG_TXE) == RESET);//等待数据转运完整，等待标志位值1，没传完数据前都是0。传完后寄存器被清空，当下次执行SendData时，标志位自动清零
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

/* 非阻塞发送: 存入缓冲后立即返回, TXE中断逐字节发送。
   2026-11-17修: 先忙等上一帧发完(TXEIE使能中=忙)——单缓冲无队列, 背靠背调用会
   抢TX指针丢字符(上电"# zero v3"与"# curr offset"两行互啃成乱码的元凶) */
void Serial_SendBuf(uint8_t *buf, uint16_t len)
{
	while (USART1->CR1 & USART_CR1_TXEIE) ;   /* 上一帧还在发: 等完(最长~6ms/70字符) */
	TX_Buf = buf;
	TX_Len = len;
	TX_Idx = 0;
	USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
}

/* ---- 调试文本帧(2026-11-30): 0xA5 + ASCII整行(含\n) + 0x5A, 语义见Serial.h ----
   主循环变体: 先等在途异步帧(CSV)发完(TXEIE清零)再阻塞逐字节发——阻塞期间
   TXEIE已关, TX中断不会插入, 帧字节连续; 阻塞时长≈(len+2)×87µs@115200
   (~100字符≈9ms), 只在打印点发生, 控制环节拍无感。 */
void Serial_SendFrameBuf(const uint8_t *p, uint16_t len)
{
	while (USART1->CR1 & USART_CR1_TXEIE) ;
	Serial_SendByte(0xA5);
	while (len--) Serial_SendByte(*p++);
	Serial_SendByte(0x5A);
}

void Serial_SendFrame(const char *s)
{
	while (USART1->CR1 & USART_CR1_TXEIE) ;
	Serial_SendByte(0xA5);
	while (*s) Serial_SendByte((uint8_t)*s++);
	Serial_SendByte(0x5A);
}

/* ISR变体: 不等TXEIE(TXE中断与本ISR同IRQ不重入, 等=死锁), 同IRQ互斥本身
   保证帧字节连续; 代价是CSV异步帧可能被劈开围着本帧(既有行为, 帧完整) */
void Serial_SendFrameISR(const char *s)
{
	Serial_SendByte(0xA5);
	while (*s) Serial_SendByte((uint8_t)*s++);
	Serial_SendByte(0x5A);
}

/* 发送字节数组 */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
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
	for(i = 0 ; i < Length; i++)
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

		for(int i = 0 ; i < Int_Length; i++)
		{
			Serial_SendByte(Int_num / Serial_Pow(10, Int_Length - i - 1)%10 + '0');
		}
		Serial_SendString(".");
		for(int j = 0 ; j < Float_Length; j++)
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
		for(int i = 0 ; i < Int_Length; i++)
		{
			Serial_SendByte(Int_num / Serial_Pow(10, Int_Length - i - 1)%10 + '0');
		}
		Serial_SendString(".");
		for(int j = 0 ; j < Float_Length; j++)
		{
			Serial_SendByte(Float_num / Serial_Pow(10, Float_Length - j - 1)%10 + '0');
		}
	}
	Serial_SendString("\n");
}

int fputc(int ch, FILE *f)
{
	USART_SendData(USART1, (uint8_t)ch);
	// 等待发送完成
	while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);
	return ch;
}
