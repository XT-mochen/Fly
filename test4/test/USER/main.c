#include "math.h"
#include "usart.h"
#include "qiya.h"
#include "nrf.h"
#include "delay.h"
#include "6050.h"
#include "dici.h"

#include "pwm.h"
#include "stm32f4xx_flash.h" 

float ax,ay,az,gx,gy,gz;
float Pitch,Roll,angle;
int16_t axx,ayy,azz;
int16_t gxx,gyy,gzz;
#define M_Pi 3.1415926
int16_t  X = 0, Y = 0, Z = 0;
//int16_t  x = 0, y = 0, z = 0;
// 磁力计校准参数 - 根据新数据重新计算
double X_offset = (460 + (-360)) / 2.0;  // X轴偏移 = 50
double Y_offset = (57 + (-854)) / 2.0;   // Y轴偏移 = -398.5
double X_scale = 1.0;

#define kp 				50.0f
#define ki 				0.001f

#define half_T 			0.0001f
float q0 = 1.0,q1 = 0.0,q2 = 0.0,q3 = 0.0;
float exInt = 0.0 ,eyInt = 0.0 ,ezInt = 0.0 ;


uint8_t Buf[32] = {0};
uint16_t temp2 = 1000;
int temp3=0;
#define	Out_YP	Out_XP
#define	Out_YI	Out_XI
#define	Out_YD	Out_XD

#define	In_YP	In_XP
#define	In_YI	In_XI
#define	In_YD	In_XD

float Out_XP=1.2f,Out_XI=0.02f,Out_XD=1.0f;
float	In_XP=0.38f,In_XI=0.01f,In_XD=1.3f;


float ZoP=1.2f,ZoI=0.02f,ZoD=1.0f;
float ZP=0.38f,ZI=0.01f,ZD=1.3f;

float wAx,ERRORX_Out_x,Out_PID_X,Last_Ax;	
float	jsdwcy,ERRORX_In_x,PID_x,Last_jsdwcy;
float wAy,ERRORY_Out_y,Out_PID_Y,Last_Ay;	
float jsdwcx,ERRORY_In_y,PID_y,Last_jsdwcx;
int wAzz;
float ERROR_Out_z,Out_PID_z,Last_Azz,wAzzz;
float wAz,Z_integral,PID_z,Last_Az;
float	speed0,speed1,speed2,speed3;
float 	pwm0=0,	pwm1=0,	pwm2=0,	pwm3=0;

float fast_sqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *) &y;
    i = 0x5f3759df - (i >> 1);  //0x5f3759df是一个平方根倒数速算法
    y = *(float *) &i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}
void MPU6050_Getjiaodu(float *Pitch, float *Roll)
{

	MPU6050_GetData(&axx, &ayy, &azz, &gxx, &gyy, &gzz);
ax= axx/1024.0f;
ay= ayy/1024.0f;
az= azz/1024.0f;

gx= gxx/16.4f;
gy= gyy/16.4f;
gz= gzz/16.4f;
	
	float vx, vy, vz,sax=ax,say=ay,saz=az; 
	float ex, ey, ez,sgx=gx,sgy=gy,sgz=gz; 

	
float norm = fast_sqrt(sax*sax+say*say+saz*saz);
    sax = sax * norm;
    say = say * norm;
    saz = saz * norm;
	
	vx = 2 * (q1*q3 - q0*q2);
	vy = 2 * (q2*q3 + q0*q1);
  vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;
	
    ex = (say * vz - saz * vy);
    ey = (saz * vx - sax * vz);
    ez = (sax * vy - say * vx);
	
	exInt += ki * ex;
	eyInt += ki * ey;
	ezInt += ki * ez;
	
	sgx += kp * ex + exInt;
	sgy += kp * ey + eyInt;
	sgz += kp * ez + ezInt;
	
	q0 = q0 + (-q1 * sgx - q2 * sgy - q3 * sgz) * half_T;
    q1 = q1 + (q0 * sgx + q2 * sgz - q3 * sgy)  * half_T;
    q2 = q2 + (q0 * sgy - q1 * sgz + q3 * sgx)  * half_T;
    q3 = q3 + (q0 * sgz + q1 * sgy - q2 * sgx)  * half_T;
	
	norm = fast_sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);

	q0 = q0 * norm;
	q1 = q1 * norm;
	q2 = q2 * norm;
	q3 = q3 * norm;
	
	
	*Pitch = asin(-2 * q1 * q3 + 2 * q0* q2)* 57.2957;
	*Roll  = atan2(2 * q2 * q3 + 2 * q0 * q1, -2 * q1 * q1 - 2 * q2* q2 + 1)* 57.2957;
	

}

void SystemClock_Config_100MHz(void) {
RCC_DeInit(); 
RCC_HSEConfig(RCC_HSE_ON);
    if ( RCC_WaitForHSEStartUp() == SUCCESS) {
       
			  RCC_HCLKConfig(RCC_SYSCLK_Div1);  // AHB ?? = 100MHz
        RCC_PCLK1Config(RCC_HCLK_Div2);   // APB1 ?? = 50MHz (????50MHz)
        RCC_PCLK2Config(RCC_HCLK_Div1);   // APB2 ?? = 100MHz
			
        RCC_PLLConfig(RCC_PLLSource_HSE, 25, 200, 2, 4);       
        RCC_PLLCmd(ENABLE);
        while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET);    
        
				FLASH_SetLatency(FLASH_Latency_3);
        FLASH_PrefetchBufferCmd(ENABLE);
        FLASH_InstructionCacheCmd(ENABLE);
        FLASH_DataCacheCmd(ENABLE);

    
        RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
        while (RCC_GetSYSCLKSource() != 0x08); 
    } 
}

uint8_t recv_buf[14];	
unsigned char step =0;
unsigned char cnt;
int16_t speed_x,speed_y;
float speed_xx,speed_yy,speed_bcx,speed_bcy,speed_bcz,speed_x_jia,speed_y_jia,speed_x_ronghe,speed_y_ronghe;
float sum_flow_x,sum_flow_y,lb_glx,lb_gly,glx,gly,jiax,jiaxx,jiay,jiaz,jia_x,jia_y,jia_z;
float jia_vx,jia_vy,jia_vz,jia_hx,jia_hy,jia_hz,g_xx,g_yy;

	float loc_errorx,loc_error_sumx,loc_pidx,last_loc_errorx;
	float loc_errory,loc_error_sumy,loc_pidy,last_loc_errory;
		
	float speed_errorx,speed_errorx_sumx,last_speed_errorx,speed_pidx;
	float speed_errory,speed_errory_sumy,last_speed_errory,speed_pidy;
	
	float 	loc_in_p =	0.1f;	
	float 	loc_in_i =	0.004f;	
	float 	loc_in_d =0.1;
	
	float 	loc_out_p =0.1f;	
	float 	loc_out_i =	0.004f;	
	float 	loc_out_d =0.1f;


float pp=0.1; 
float g; 
float gl=300; 
float jia=0.1; 

float lb_ax,lb_ay,lb_az; 

	float kaermam_ax(float in,float in2){
		
		
		pp=pp+gl;
			g = pp/(pp+jia);
			lb_ax = in2+ g*(in-in2);	
			pp=(1-g)*pp;
			return lb_ax;	
	}
	
		float kaermam_ay(float in,float in2){
			pp=pp+gl;
			g = pp/(pp+jia);
			lb_ay = in2+ g*(in-in2);	
			pp=(1-g)*pp;
			return lb_ay;	
	}
		
		float kaermam_az(float in,float in2){
			pp=pp+gl;
			g = pp/(pp+jia);
			lb_az = in2+ g*(in-in2);	
			pp=(1-g)*pp;
			return lb_az;	
	}
		
	float kaermamx(float input,float input2)
	{
	float k = 0.5;
	speed_x_ronghe= k*input+(1-k)*(speed_x_ronghe+input2);
	return speed_x_ronghe;	
	}



		float kaermamy(float input,float input2)
	{
	float k = 0.5;
	speed_y_ronghe= k*input+(1-k)*(speed_y_ronghe+input2);
	return speed_y_ronghe;	
	}
	

#define LPF_1_(hz,t,in,out) ((out) += ( 1 / ( 1 + 1 / ( (hz) *3.14f *(t) ) ) ) *( (in) - (out) ))	//??????
float presure,use_qiya=0;//温度补偿后的气压值 单位mpar 毫帕
float qiya,qiyaerr,qiyaerr_jf,qiyaerr_last,qiya_pid,qiyaspeed,qiyaout,gao,gaoh,lb_az;
float qiyaspeed_err,qiyaspeed_err_jf,qiyaspeed_err_last,qiyaspeed_pid;
float qiyap = 0.2f,qiyai = 0.1f,qiyad = 0.1f;
float qiyaspeedp = 0.2f,qiyaspeedi = 0.1f,qiyaspeedd = 0.1f;
	int zhix =0,zhiy =0,zhiz;

float sin_pitch,cos_pitch,sin_roll,cos_roll,sin_yaw,cos_yaw;
float r11,r12,r13,r21,r22,r23,r31,r32,r33;
float sp_x,sp_y,sp_z;	
int main()
{
	
SystemClock_Config_100MHz();	

Serial_Init();
HMC5883L_Init();
MPU6050_Init();
NRF24L01_Init();
IIC_Init();
spl0601_init();	
TIM2_PWM_Init();
	PWM_SetCompare1(1000);	
	PWM_SetCompare2(1000);
	PWM_SetCompare3(1000);
	PWM_SetCompare4(1000);	
	Delay_ms(6000);
while(1)
{

	if (NRF24L01_Get_Value_Flag() == 0)
		{
			NRF24L01_GetRxBuf(Buf);
			
		}	
	if(Buf[1]==10){
	
	temp2+=3;		
	if(temp2>2000){temp2 =2000;}	
	}else if(Buf[1]==5){
	temp2-=3;
	if(temp2<=1000)temp2 =1000;
	}		
zhiz=Buf[2]+10;	
	if(zhiz==30){
	
	temp3-=2;		
	if(temp3>175){temp3 =-175;}	
	}else if(zhiz==10){
	temp3+=2;
	if(temp3<-175)temp3 =175;
	}	
zhix = Buf[3]-10;
zhiy = Buf[4]-10;		
HMC5883L_GetData(&X,&Y,&Z);
// 磁力计校准 - 使用新计算的偏移量
X = (X - X_offset) * X_scale;
Y = Y - Y_offset;

// 计算角度并确保范围正确
float angle_rad = atan2(Y, X);
angle = angle_rad * (180.0f / M_Pi);

// 确保角度在-180到+180范围内
if(angle > 180.0f) {
    angle -= 360.0f;
} else if(angle < -180.0f) {
    angle += 360.0f;
}
	
MPU6050_Getjiaodu( &Pitch,  &Roll);	

//sin_pitch =sin(Pitch*3.14/180);
//cos_pitch =cos(Pitch*3.14/180);	
//sin_roll =sin(Roll*3.14/180);
//cos_roll =cos(Roll*3.14/180);
//sin_yaw =sin(angle*3.14/180);
//cos_yaw =cos(angle*3.14/180);

//r11= cos_yaw*cos_pitch;
//r12 =cos_yaw*sin_pitch*sin_roll-sin_yaw*cos_roll;
//r13 =cos_yaw*sin_pitch*cos_roll+sin_yaw*sin_roll;

//r21 =sin_yaw*cos_pitch;
//r22 =sin_yaw*sin_pitch*sin_roll+cos_yaw*cos_roll;
//r23 =sin_yaw*sin_pitch*cos_roll-cos_yaw*sin_roll;

//r31 = -sin_pitch;
//r32 = cos_pitch*sin_roll;
//r33 = cos_pitch*cos_roll;

//sp_x = r11*ax+r12*ay+r13*az;
//sp_y = r21*ax+r22*ay+r23*az;
//sp_z = r31*ax+r32*ay+r33*az-9.81;

presure = user_spl0601_get_presure();	
qiya =96945-presure;


//jiaz+=sp_z;
jiaz+=az;
kaermam_az(qiya,jiaz);
	gao+=lb_az;
if(gao > 500) gao = 500;
if(gao < 10) gao = 10;

	qiyaerr = temp2+500-gao;
qiyaerr_jf += qiyaerr;


	if(qiyaerr_jf > 100) qiyaerr_jf = 100;
	if(qiyaerr_jf < -100 )qiyaerr_jf = -100;
	qiya_pid = qiyaerr*qiyap+qiyaerr_jf*qiyai+(qiyaerr-qiyaerr_last)*qiyad;//
	qiyaerr=qiyaerr_last;
qiyaspeed_err=qiya_pid-lb_az;
//	qiyaspeed_err=temp2-lb_az;
	qiyaspeed_err_jf += qiyaspeed_err;


	if(qiyaspeed_err_jf > 200) qiyaspeed_err_jf = 200;
	if(qiyaspeed_err_jf < -200 )qiyaspeed_err_jf = -200;
	qiyaspeed_pid = qiyaspeed_err*qiyaspeedp+qiyaspeed_err_jf*qiyaspeedi+(qiyaspeed_err-qiyaspeed_err_last)*qiyaspeedd;

	qiyaspeed_err=qiyaspeed_err_last;
	if(qiyaspeed_pid < 0) qiyaspeed_pid = 0;
	
	
speed_x = 	recv_buf[2]+(recv_buf[3]<<8);
speed_y	= 	recv_buf[4]+(recv_buf[5]<<8);
speed_xx=speed_x;
speed_yy=speed_y;
LPF_1_(0.5,0.1,speed_xx,speed_bcx);
LPF_1_(0.5,0.1,speed_yy,speed_bcy);
LPF_1_(0.5,0.1,gy,g_yy);
LPF_1_(0.5,0.1,gx,g_xx);



 kaermamx(g_xx*5,speed_bcx);
 kaermamy(g_yy*5,-speed_bcy);

//jiax+=sp_x;
//jiay+=sp_y;

jiax+=ax;
jiay+=ay;
kaermam_ax(speed_x_ronghe,jiay);
kaermam_ay(speed_y_ronghe,jiax);

	sum_flow_x += lb_ax;
	sum_flow_y += lb_ay;
	if(sum_flow_x > 100) sum_flow_x = 100;
	if(sum_flow_x < -100 )sum_flow_x = -100;
	if(sum_flow_y > 100) sum_flow_y = 100;
	if(sum_flow_y < -100 )sum_flow_y = -100;

loc_errorx  =  0- sum_flow_x;	
	loc_error_sumx +=loc_errorx;
	if(loc_error_sumx >  100)	loc_error_sumx =  100;
	else if(loc_error_sumx < -100)	loc_error_sumx = -100;

	loc_pidx =loc_errorx*loc_out_p +loc_error_sumx*loc_out_i+(loc_errorx - last_loc_errorx)*loc_out_d;
	last_loc_errorx = loc_errorx;

	speed_errorx =loc_pidx - lb_ax;
	speed_errorx_sumx +=speed_errorx; 
	if(speed_errorx_sumx >  100)	speed_errorx_sumx =  100;
	else if(speed_errorx_sumx < -100)	speed_errorx_sumx = -100;
	speed_pidx =speed_errorx *loc_in_p + speed_errorx_sumx*loc_in_i +(speed_errorx -last_speed_errorx)*loc_in_d;
	last_speed_errorx =speed_errorx;

loc_errory  =  0- sum_flow_y;	
	loc_error_sumy +=loc_errory;
	if(loc_error_sumy >  100)	loc_error_sumy =  100;
	else if(loc_error_sumy < -100)	loc_error_sumy = -100;

	loc_pidy =loc_errory*loc_out_p +loc_error_sumy*loc_out_i+(loc_errory - last_loc_errory)*loc_out_d;
	last_loc_errory = loc_errory;

	speed_errory =loc_pidy -lb_ay;
	speed_errory_sumy +=speed_errory;
	if(speed_errory_sumy >  100)	speed_errory_sumy =  100;
	else if(speed_errory_sumy < -100)	speed_errory_sumy = -100;
	speed_pidy = speed_errory*loc_in_p +speed_errory_sumy*loc_in_i +(speed_errory -last_speed_errory)*loc_in_d;
	last_speed_errory = speed_errory;	
	
//	wAx  = 0- Pitch;	
wAx  = zhiy+speed_pidy- Pitch;	
	if (temp2>20)ERRORX_Out_x += wAx,ERRORX_Out_x += wAx,ERRORX_Out_x += wAx;
	else		ERRORX_Out_x = 0;
	if(ERRORX_Out_x >  1500)	ERRORX_Out_x =  1500;
	else if(ERRORX_Out_x < -1500)	ERRORX_Out_x = -1500;
	
	Out_PID_X = wAx*Out_XP + ERRORX_Out_x*Out_XI + (wAx-Last_Ax)*Out_XD;	
	Last_Ax=wAx;
jsdwcy = Out_PID_X - gy;	

	if (temp2>20)ERRORX_In_x += jsdwcy;
	else		ERRORX_In_x = 0;
	if(ERRORX_In_x >  500)	ERRORX_In_x =  500;
	else if(ERRORX_In_x < -500)	ERRORX_In_x = -500;	
	
	PID_x = jsdwcy * In_XP + ERRORX_In_x * In_XI + (jsdwcy - Last_jsdwcy) * In_XD;
	Last_jsdwcy =jsdwcy ;
	if(PID_x >  500)	PID_x =  500;	//输出量限幅
	if(PID_x < -500)	PID_x = -500;

//wAy  =0- Roll;	
wAy  =zhix+speed_pidx- Roll;		
	if (temp2>20)
	ERRORY_Out_y += wAy,ERRORY_Out_y += wAy,ERRORY_Out_y += wAy;	//????(???????????)
	else ERRORY_Out_y=0;
		 if(ERRORY_Out_y >  1500)	ERRORY_Out_y =  1500;
	else if(ERRORY_Out_y < -1500)	ERRORY_Out_y = -1500;	//????
	
	Out_PID_Y = wAy * Out_YP + ERRORY_Out_y * Out_YI + (wAy-Last_Ay)*Out_YD;	//??PID
	Last_Ay=wAy;
	jsdwcx = 	Out_PID_Y - gx;

	if (temp2>20)
	ERRORY_In_y += jsdwcx;  //????(???????????)
	else ERRORY_In_y = 0;
		 if(ERRORY_In_y >  500)	ERRORY_In_y =  500;
	else if(ERRORY_In_y < -500)	ERRORY_In_y = -500;	//????
	
	PID_y = jsdwcx * In_YP + ERRORY_In_y * In_YI + ( jsdwcx -Last_jsdwcx) * In_YD;	//??PID
	Last_jsdwcx=jsdwcx;
	if(PID_y > 500)	PID_y =  500;	//输出量限幅
	if(PID_y <-500)	PID_y = -500;
//	
wAzz=	temp3-angle;
// 确保角度差在-180到180范围内
if(wAzz > 180){wAzz -= 360;}
else if(wAzz < -180){wAzz += 360;}

	if (temp2>20){
	ERROR_Out_z += wAzz;ERROR_Out_z += wAzz;ERROR_Out_z += wAzz;
	}
	else {ERROR_Out_z=0;}
		 if(ERROR_Out_z >  1500)	ERROR_Out_z =  1500;
	else if(ERROR_Out_z < -1500)	ERROR_Out_z = -1500;	//????
	
	Out_PID_z = wAzz * ZoP + ERROR_Out_z * ZoI + (wAzz-Last_Azz)*ZoD;	//??PID
	Last_Azz=wAzz;
	
wAz = Out_PID_z- gz;
	
	if(temp2 > 20)	Z_integral += wAz;	//Z轴积分
	else		Z_integral = 0;		//油门小于40积分清零
		 if(Z_integral >  500.0f)	Z_integral =  500.0f;	//积分限幅
	else if(Z_integral < -500.0f)	Z_integral = -500.0f;	//积分限幅

	PID_z = wAz * ZP + Z_integral * ZI + (wAz - Last_Az) * ZD;
	Last_Az = wAz;

	if(PID_z >  500)	PID_z =  500;	//输出量限幅
	if(PID_z < -500)	PID_z = -500;
	


	// 修改后的代码（修正控制方向）：
	speed0 = (int)(  PID_x + PID_y + PID_z);  // 电机0（逆时针）：+ PID_z
	speed1 = (int)(  PID_x - PID_y - PID_z);  // 电机1（顺时针）：- PID_z
	speed2 = (int)(0 - (PID_x + PID_y) + PID_z);  // 电机2（逆时针）：+ PID_z  
	speed3 = (int)(  PID_y - PID_x - PID_z);  // 电机3（顺时针）：- PID_z
/*
	speed0 = (int)(  PID_x + PID_y);
	speed1 = (int)(  PID_x - PID_y);
	speed2 = (int)(0-PID_x - PID_y);
	speed3 = (int)(  PID_y - PID_x);
*/
/*
pwm0=qiyaspeed_pid+speed0;
if(pwm0 > 2000)	pwm0 = 2000;	//?????
	else if(pwm0 <1000)	pwm0 = 1000;
pwm1=qiyaspeed_pid+speed1;
if(pwm1 > 2000)	pwm1 = 2000;	//?????
	else if(pwm1 <1000)	pwm1 = 1000;
pwm2=qiyaspeed_pid+speed2;
if(pwm2 > 2000)	pwm2 = 2000;	//?????
	else if(pwm2 <1000)	pwm2 = 1000;
pwm3=qiyaspeed_pid+speed3;
if(pwm3 > 2000)	pwm3 = 2000;	//?????
	else if(pwm3 <1000)	pwm3 = 1000;
*/
pwm0=temp2+speed0;
if(pwm0 > 2000)	pwm0 = 2000;	//?????
	else if(pwm0 <1000)	pwm0 = 1000;
pwm1=temp2+speed1;
if(pwm1 > 2000)	pwm1 = 2000;	//?????
	else if(pwm1 <1000)	pwm1 = 1000;
pwm2=temp2+speed2;
if(pwm2 > 2000)	pwm2 = 2000;	//?????
	else if(pwm2 <1000)	pwm2 = 1000;
pwm3=temp2+speed3;
if(pwm3 > 2000)	pwm3 = 2000;	//?????
	else if(pwm3 <1000)	pwm3 = 1000;

PWM_SetCompare1(pwm0);	
PWM_SetCompare2(pwm1);
PWM_SetCompare3(pwm2);
PWM_SetCompare4(pwm3);	

Serial_SendByte(0X03);
Serial_SendByte(~0X03);

//Serial_SendByte((int)gao);
//Serial_SendByte((int)gao>>8);

//Serial_SendByte((int),jiay);
//Serial_SendByte((int),jiay>>8);

Serial_SendByte((int)speed2);
Serial_SendByte((int)speed2>>8);

Serial_SendByte(~0X03);
Serial_SendByte(0X03);	
/*
PWM_SetCompare1(temp2);
PWM_SetCompare2(temp2);
PWM_SetCompare3(temp2);
PWM_SetCompare4(temp2);
*/
	}
}
void USART1_IRQHandler(void)
{
    // ??????????
    if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {

        uint8_t received_data = USART_ReceiveData(USART1);
        
//Serial_SendByte(received_data);
      switch(step)
		{
			case 0:recv_buf[0] = received_data;
			if(recv_buf[0] == 0xfe){
				
			step = 1;
			}else {step = 0;}
			break;
			
			case 1:recv_buf[1] = received_data;
			if(recv_buf[1] == 0x0a){
			step = 2;
				cnt = 2;
			}else {step = 0;}
			break;
			
			case 2:recv_buf[cnt] = received_data;
			cnt++;
			if(cnt>12){step = 3;
			}else {step = 2;}
			break;
			
			case 3:recv_buf[cnt] = received_data;
			if(recv_buf[cnt] == 0x55){
				step = 0;
			}
			break;
			
			}
//		
			
			USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
    
    // ?????????????,?????
    if(USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        // ??????
        USART_ClearFlag(USART1, USART_FLAG_ORE);
        USART_ReceiveData(USART1); // ??DR????????
    }
}
