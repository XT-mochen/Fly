#include "stm32f10x.h"                  // Device header

void uart_init(){

	
RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	
		
	

GPIO_InitTypeDef gpio;
	gpio.GPIO_Pin =GPIO_Pin_9;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	gpio.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_Init(GPIOA,&gpio);
	
	gpio.GPIO_Pin = GPIO_Pin_10;//PA10
  gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;//浮空输入
  GPIO_Init(GPIOA, &gpio);//初始化GPIOA.10 
	

	
USART_InitTypeDef  usart;	
	usart.USART_BaudRate = 9600;//串口波特率
	usart.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	usart.USART_StopBits = USART_StopBits_1;//一个停止位
	usart.USART_Parity = USART_Parity_No;//无奇偶校验位
	usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制
	usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
	USART_Init(USART1, &usart); //初始化串口1


USART_Cmd(USART1, ENABLE); 

}



void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1, Byte);		//????????????,???USART????????
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	//??????

}