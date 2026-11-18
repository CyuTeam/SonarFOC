#include "Serial.h"


uint32_t DMA_Rece_Buf1[100] = {0};
void Serial_SendFloatNumber(float FloatNumber,uint8_t Int_Length, uint8_t Float_Length);


void Serial_Init(uint32_t bound)
{
//GPIO�˿�����
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    DMA_InitTypeDef DMA_InitStructure;
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);	//����NVIC�жϷ���2:2λ��ռ���ȼ���2λ��Ӧ���ȼ�  
	
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1|RCC_APB2Periph_GPIOA|RCC_APB2Periph_AFIO,ENABLE); //ʹ��USART1��GPIOAʱ��
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE); //ʹ��DMA����

    USART_DeInit(USART1);  //��λ����1
   //USART1_TX   PA.9
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9; //PA.9
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; //�����������
    GPIO_Init(GPIOA, &GPIO_InitStructure); //��ʼ��PA9
   
    //USART1_RX  PA.10
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;//��������
    GPIO_Init(GPIOA, &GPIO_InitStructure);  //��ʼ��PA10

    //Usart1 NVIC ����
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0 ;//��ռ���ȼ�1
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2; //�����ȼ�1
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; //IRQͨ��ʹ��
    NVIC_Init(&NVIC_InitStructure); //����ָ���Ĳ�����ʼ��VIC�Ĵ���
  
   //USART ��ʼ������
		USART_InitStructure.USART_BaudRate = bound;
		USART_InitStructure.USART_WordLength = USART_WordLength_8b;//�ֳ�Ϊ8λ���ݸ�ʽ
		USART_InitStructure.USART_StopBits = USART_StopBits_1;//һ��ֹͣλ
		USART_InitStructure.USART_Parity = USART_Parity_No;//����żУ��λ
		USART_InitStructure.USART_HardwareFlowControl =USART_HardwareFlowControl_None;//��Ӳ������������
		USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx; //�շ�ģʽ

    USART_Init(USART1, &USART_InitStructure); //��ʼ������
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);//���������ж�
    USART_DMACmd(USART1,USART_DMAReq_Rx,ENABLE);   //ʹ�ܴ���1 DMA����
    USART_Cmd(USART1, ENABLE);                   //ʹ�ܴ��� 
 
    //��Ӧ��DMA����
		DMA_DeInit(DMA1_Channel5);   //��DMA1��ͨ��5�Ĵ�������Ϊȱʡֵ  ����1��Ӧ����DMAͨ��5
		DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&USART1->DR; //DMA����usart����ַ
		DMA_InitStructure.DMA_MemoryBaseAddr = (u32)DMA_Rece_Buf1;  //DMA�ڴ����ַ
		DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;  //���ݴ��䷽�򣬴������ȡ���͵��ڴ�
		DMA_InitStructure.DMA_BufferSize = DMA_Rec_Len1;  //DMAͨ����DMA����Ĵ�С
		DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable; //�����ַ�Ĵ�������
		DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;  //�ڴ��ַ�Ĵ�������
		DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; //���ݿ���Ϊ8λ
		DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte; //���ݿ���Ϊ8λ
		DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;  //��������������ģʽ
		DMA_InitStructure.DMA_Priority = DMA_Priority_Medium; //DMAͨ�� xӵ�������ȼ� 
		DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;  //DMAͨ��xû������Ϊ�ڴ浽�ڴ洫��
		DMA_Init(DMA1_Channel5, &DMA_InitStructure);  //����DMA_InitStruct��ָ���Ĳ�����ʼ��DMA��ͨ��

    DMA_Cmd(DMA1_Channel5, ENABLE);  //��ʽ����DMA����
}

//���»ָ�DMAָ��
void MYDMA1_Enable(DMA_Channel_TypeDef*DMA_CHx)
{ 
	DMA_Cmd(DMA_CHx, DISABLE );  //�ر�USART1 TX DMA1��ָʾ��ͨ��    
 	DMA_SetCurrDataCounter(DMA_CHx,DMA_Rec_Len1);//DMAͨ����DMA����Ĵ�С
 	DMA_Cmd(DMA_CHx, ENABLE);  //��USART1 TX DMA1��ָʾ��ͨ��  
}	


/*  ����һ�ж�ִ�к���   */
int Usart1_Rec_Cnt;
float Target =0;
float Ulimit_Cmd = 0;   /* 'U' command: runtime voltage_limit override, main.c clamps 4.0~7.0, 0=default */ //����Ŀ��ֵ
char str[10];
void USART1_IRQHandler(void)                //����1�жϷ������
{
	 char  num[10]={0};
	 int i = 1; 
   int j = 0;
	 if(USART_GetITStatus(USART1, USART_IT_IDLE) != RESET) //�����ж�
		{
			 USART_ReceiveData(USART1);//��ȡ����
			 Usart1_Rec_Cnt =DMA_Rec_Len1-DMA_GetCurrDataCounter(DMA1_Channel5); //����ӱ�֡���ݳ���
			 sprintf(str,"%s",(char *)DMA_Rece_Buf1);
			 memset(DMA_Rece_Buf1, 0, Usart1_Rec_Cnt);      //���
			 //***********֡���ݴ�������************/
			 if((str[0] == 'T' || str[0] == 'U') && str[Usart1_Rec_Cnt-1] == '\n')//���ݵ�һλ�����ݵ����һλ
			 {
					 if(str[1] != '-')//���ܵ�������Ϊ����
					 {
						 while (str[i] != '\n' && (isdigit(str[i]) || str[i] == '.')) {num[j++] = str[i++];}
						 if (str[0] == 'U') Ulimit_Cmd = atof(num); else Target = atof(num);
//						 Serial_SendFloatNumber(Target,3,2);
					 } 
					 else//���յ�������Ϊ����
					 {
						 i=2;
						 while (str[i] != '\n' && (isdigit(str[i]) || str[i] == '.')) {num[j++] = str[i++];}
						 if (str[0] == 'U') Ulimit_Cmd = -(atof(num)); else Target = -(atof(num));
//						 Serial_SendFloatNumber(Target,3,2);
					}
					Serial_SendString(str);
			 }
			 else
			 {
				   Serial_SendString((char *)"Input format error\n");
			 }
			 USART_ClearITPendingBit(USART1,USART_IT_IDLE);         //����жϱ�־
			 MYDMA1_Enable(DMA1_Channel5);                  //�ָ�DMAָ�룬�ȴ���һ�εĽ���
			 Usart1_Rec_Cnt=0;
		}
		memset(str, 0, Usart1_Rec_Cnt);      //���
		memset(num, 0, Usart1_Rec_Cnt);      //���
}



//��Ƭ�����ڷ���һ���ֽ�
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1,Byte);
	while(USART_GetFlagStatus(USART1,USART_FLAG_TXE) == RESET);//�ȴ�����ת���������ȴ���־λֵ1��û��������ǰ����0�������Ĵ�������գ����´�ִ��SendDataʱ����־λ�Զ�����
}

//������ÿһλ��
uint32_t Serial_Pow(uint32_t x, uint32_t y)
{
	uint32_t Result = 1;
	while(y--)
		{
			Result = Result * x;
		}
		return Result;
}

//��������
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for(i = 0; i < Length; i++)
	{
		Serial_SendByte(Array[i]);
	}
}

/*�����ַ���*/
void Serial_SendString(const char* str) {
    while (*str) {
        Serial_SendByte(*str++);
    }
}

//����һ������
void Serial_SendNumber(uint32_t Number,uint8_t Length)
{
	uint8_t i;
	for(i = 0 ; i < Length; i++)
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1)%10 + '0');
	}
}

//��������������
void Serial_SendFloatNumber(float FloatNumber,uint8_t Int_Length, uint8_t Float_Length)
{
	if (FloatNumber > 0 || FloatNumber == 0)
	{
		uint32_t Int_num = (uint32_t)FloatNumber;
		uint32_t Float_num = FloatNumber * Serial_Pow(10,Float_Length);
		
//		Float_num = Float_num % 600;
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
//		Float_num = Float_num % 600;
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









