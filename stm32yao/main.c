#include "stm32f10x.h" 
#include "uart.h"
#include "delay.h"
#include "adc.h"
#include "nrf.h"
uint16_t ADValue,ADValue1,ADValue2,ADValue3,adc_volt0,adc_zhi0,adc_zhi1,adc_zhi2,adc_zhi3;			//??AD???

int main(){
	AD_Init();				//AD???
	uart_init();
	
 

	NRF24L01_Init();

	
	
while(1){
	ADValue = AD_GetValue(ADC_Channel_4);				
	ADValue1 = AD_GetValue(ADC_Channel_5);
	ADValue2 = AD_GetValue(ADC_Channel_6);
	ADValue3 = AD_GetValue(ADC_Channel_7);
	
	adc_volt0 = 4100-ADValue;
					if(adc_volt0>3000){
						adc_zhi0=10;
						
					}else if(adc_volt0<100){
						adc_zhi0=5;
						
					}else {adc_zhi0 =8;}
		
		if(ADValue1>3000){
					adc_zhi1=20;}else
					if(ADValue1<100){
					adc_zhi1=0;}else{adc_zhi1=10;}
		
		if(ADValue2>3000){
					adc_zhi2=20;}else
					if(ADValue2<100){
					adc_zhi2=0;}else{adc_zhi2=10;}
		
		if(ADValue3>3000){
					adc_zhi3=20;}else
					if(ADValue3<100){
					adc_zhi3=0;}else{adc_zhi3=10;}			
					
	uint8_t Buf[32] = {5, adc_zhi0, adc_zhi1, adc_zhi2, adc_zhi3, 0x11};	
	NRF24L01_SendBuf(Buf);
	
	Serial_SendByte(0x03);
	Serial_SendByte(~0x03);
	Serial_SendByte((int)adc_zhi2);
	Serial_SendByte((int)adc_zhi2>>8);
	Serial_SendByte(~0x03);
	Serial_SendByte(0x03);	

}

}

