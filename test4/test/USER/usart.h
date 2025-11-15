#ifndef __usart_H
#define __usart_H
#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_usart.h"


void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);

#endif

