#include "usart.h"
#include "misc.h"
//void Serial_Init(void)
//{
//	/*????*/
//	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);	//??USART1???
//	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);	//??GPIOA???
//	
//	/*GPIO???*/
//	GPIO_InitTypeDef GPIO_InitStructure;
//	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9|GPIO_Pin_10;
//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
//	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; 
//	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
//	GPIO_Init(GPIOA, &GPIO_InitStructure);					//?PA9????????????
//	
//	GPIO_PinAFConfig(GPIOA,GPIO_PinSource9,GPIO_AF_USART1);
//	GPIO_PinAFConfig(GPIOA,GPIO_PinSource10,GPIO_AF_USART1);
//	/*USART???*/
//	USART_InitTypeDef USART_InitStructure;					//???????
//	USART_InitStructure.USART_BaudRate = 19200;				//???
//	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;	//?????,???
//	USART_InitStructure.USART_Mode = USART_Mode_Tx|USART_Mode_Rx;			//??,???????
//	USART_InitStructure.USART_Parity = USART_Parity_No;		//????,???
//	USART_InitStructure.USART_StopBits = USART_StopBits_1;	//???,??1?
//	USART_InitStructure.USART_WordLength = USART_WordLength_8b;		//??,??8?
//	USART_Init(USART1, &USART_InitStructure);				//????????USART_Init,??USART1
//	
//	/*USART??*/
//	USART_Cmd(USART1, ENABLE);								//??USART1,??????
//}

/**
  * ?    ?:????????
  * ?    ?:Byte ????????
  * ? ? ?:?
  */
//void Serial_SendByte(uint8_t Byte)
//{
//	USART_SendData(USART1, Byte);		//????????????,???USART????????
//	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	//??????
//	/*?????????????????????,?????,???????*/
//}
void Serial_SendByte(uint8_t Byte)
{
	
	while (!(USART1->SR&USART_SR_TXE));	//??????
	USART1->DR=(Byte&0xff);
}


void Serial_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    
    
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    
  
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    
   
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);
    
    // USART????
    USART_InitStructure.USART_BaudRate = 19200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    
    // ???USART1
    USART_Init(USART1, &USART_InitStructure);
    
    // ??USART1????
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    
    // ??USART1
    USART_Cmd(USART1, ENABLE);
		
		NVIC_InitTypeDef NVIC_InitStructure;
    
    // ??USART1????
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
		
}




