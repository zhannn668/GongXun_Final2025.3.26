#include "command_function.h"
#include "usart.h"
#include "motor_receive.h"

uint8_t Receive_Mode = 0;
struct Stepping_Motor_Param Stepping_Motor = {0x00,0,0,0xFF,0x6B,0,0,0};
uint8_t Command_Receive[10] = {0};
//uint8_t Command_Receive_1[6] = {0};
/*1.命令功能：控制闭环电机相对运动的角度，即位置模式控制*/
void Control_Stepping_Motor_Speed_Pulse(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t motor_speed_pulse[9] = {0};
	uint8_t temp_dir_speed = 0;
	
	motor_speed_pulse[0] = Stepping_Motor_Wheel->Motor_Address;
	motor_speed_pulse[1] = 0xFD;
	
	if(Stepping_Motor_Wheel->Motor_Direction > 1)
		Stepping_Motor_Wheel->Motor_Direction = 0;
	temp_dir_speed = (Stepping_Motor_Wheel->Motor_Direction<<4)|(uint8_t)(Stepping_Motor_Wheel->Motor_Speed>>8);
					/*注意逻辑或||(与&&)、按位或|(与&)的区别，逻辑或只是返回一个布尔值*/
	motor_speed_pulse[2] = temp_dir_speed;
	
	motor_speed_pulse[3] = (uint8_t)Stepping_Motor_Wheel->Motor_Speed;
	motor_speed_pulse[4] = Stepping_Motor_Wheel->Motor_Acceleration;
	
	motor_speed_pulse[5] = Stepping_Motor_Wheel->Pulse_Number>>16;
	motor_speed_pulse[6] = (Stepping_Motor_Wheel->Pulse_Number<<16)>>24;
	motor_speed_pulse[7] = (uint8_t)Stepping_Motor_Wheel->Pulse_Number;
	
	motor_speed_pulse[8] = Stepping_Motor_Wheel->Check_Byte;
	
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_speed_pulse,9,0xffff);
	uint8_t time1 = 0;
	while(FLAG == 0)
	{
		time1++;
		if(time1>10){
			time1 = 0;
			HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_speed_pulse,6,0xffff);/*保护措施：如果10ms还没有返回值，
			为了避免卡死在这个循环里，再发一次命令给电机*/
		}
		vTaskDelay(1);
	}
	FLAG = 0;
}							
/****************************************************/

/*2.命令功能：控制闭环电机的正反转，即速度模式控制*/
void Control_Stepping_Motor_Speed(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t motor_speed[6] = {0};
	uint8_t temp_dir_and_speed = 0;
	
	motor_speed[0] = Stepping_Motor_Wheel->Motor_Address;
	motor_speed[1] = 0xF6;

	if(Stepping_Motor_Wheel->Motor_Direction > 1)
		Stepping_Motor_Wheel->Motor_Direction = 0;
	temp_dir_and_speed = (Stepping_Motor_Wheel->Motor_Direction<<4)|(uint8_t)(Stepping_Motor_Wheel->Motor_Speed>>8);
	motor_speed[2] = temp_dir_and_speed;
	
	motor_speed[3] = (uint8_t)Stepping_Motor_Wheel->Motor_Speed;
	motor_speed[4] = Stepping_Motor_Wheel->Motor_Acceleration;
	
	motor_speed[5] = Stepping_Motor_Wheel->Check_Byte;
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_speed,6,0xffff);
	uint8_t time2 = 0;
	while(FLAG == 0)
	{
		time2++;
		if(time2>10){
			time2 = 0;
			HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_speed,6,0xffff);/*保护措施：如果10ms还没有返回值，
			为了避免卡死在这个循环里，再发一次命令给电机*/
		}
		vTaskDelay(1);
	}
	FLAG = 0;
}
/*************************************************/

/*3.命令功能：读取电机实时位置(转过的角度)*/
int32_t Read_Stepping_Motor_Angle(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t Command_Transmit_1[3] = {0,0x36,0x6B};
	int32_t Stepping_Motor_Angle = 0;
	int32_t Stepping_Motor_Position = 0;
	
	Receive_Mode = Get_Angle_Receive_Mode;  /*将接收模式设定为：读取电机角度累计值*/
	Command_Transmit_1[0] = Stepping_Motor_Wheel->Motor_Address;
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)Command_Transmit_1,3,0xffff);
	/*发送完命令之后，进入串口接收中断。在串口中断中完成数据的接收后再执行下面的数据处理*/
	//while(FLAG != 6-1){}
	Stepping_Motor_Position = (int32_t)(((int32_t)Command_Receive[1]<<24)|
										((int32_t)Command_Receive[2]<<16)|
										((int32_t)Command_Receive[3]<<8) |
										((int32_t)Command_Receive[4]<<0));
	Stepping_Motor_Angle = (float)Stepping_Motor_Position * 0.005493f;
	for(uint8_t temp = 0; temp < 6 ;temp++)
		Command_Receive[temp] = 0;
	return Stepping_Motor_Angle;
//	return Stepping_Motor_Position;
}
/********************************************************************/

/*4.命令功能：读取位置误差*/
int16_t Read_Stepping_Motor_Angle_Error(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t Command_Transmit_2[3] = {0,0x39,0x6B};
	
	int16_t Stepping_Motor_Position_Error = 0;
	int16_t Stepping_Motor_Angle_Error = 0;
	
	Receive_Mode = Get_Error_Receive_Mode;  /*将接收模式设定为：读取位置误差*/
	Command_Transmit_2[0] = Stepping_Motor_Wheel->Motor_Address;
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)Command_Transmit_2,3,0xffff);
	
	//while(FLAG != 4){}
	Stepping_Motor_Position_Error = (int16_t)((int16_t)Command_Receive[1]<<8|
											 (int16_t)Command_Receive[2]<<0);
	Stepping_Motor_Angle_Error = (Stepping_Motor_Position_Error * 360) / 65535;
	for(uint8_t temp = 0; temp < 4 ;temp++)
		Command_Receive[temp] = 0;
		
	return Stepping_Motor_Angle_Error;
}
/*********************************************************************/

/*5.命令功能：读取编码器值*/
uint16_t Read_Stepping_Motor_Ecoder(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t Command_Transmit_3[3] = {0,0x30,0x6B};
	uint16_t Stepping_Motor_Ecoder = 0;
	
	Receive_Mode = Get_Encoder_Receive_Mode;
	Command_Transmit_3[0] = Stepping_Motor_Wheel->Motor_Address;
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)Command_Transmit_3,3,0xffff);
	
	//while(FLAG != 4-1){}
	Stepping_Motor_Ecoder = (uint16_t)((uint16_t)Command_Receive[1]<<8|
										(uint16_t)Command_Receive[2]<<0);
	for(uint8_t temp = 0; temp < 4 ;temp++)
		Command_Receive[temp] = 0;

	return Stepping_Motor_Ecoder;
}
/****************************************************/

/*6.命令功能：读取输入脉冲数*/
int32_t Read_Stepping_Motor_Pulse(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t Command_Transmit_4[3] = {0,0x33,0x6B};
	int32_t Stepping_Motor_Pulse = 0;
	
	Receive_Mode = Get_Pulse_Receive_Mode;
	Command_Transmit_4[0] = Stepping_Motor_Wheel->Motor_Address;
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)Command_Transmit_4,3,0xffff);
	uint8_t time = 0;
	while(Receive_Mode == Get_Pulse_Receive_Mode){
		time++;
		if(time > 10){
			time = 0;
			HAL_UART_Transmit(Usart_Handle,(uint8_t *)Command_Transmit_4,3,0xffff);
		}
		vTaskDelay(1);
	}
	Stepping_Motor_Pulse = (int32_t)(((int32_t)Command_Receive[1]<<24)|
									 ((int32_t)Command_Receive[2]<<16)|
									 ((int32_t)Command_Receive[3]<<8) |
									 ((int32_t)Command_Receive[4]<<0));
	for(uint8_t temp = 0; temp < 6 ;temp++)
		Command_Receive[temp] = 0;
	return Stepping_Motor_Pulse;
}
/***********************************************************/

/*7.命令功能:获取四个电机的位置平均值*/
int32_t Get_Average_Position_Value(void)
{
	int32_t motor_angle0x01,motor_angle0x02,motor_angle0x03,motor_angle0x04 = 0;
	int32_t average_motor_angle = 0;
	Stepping_Motor.Motor_Address = 0x01;
	motor_angle0x01 = Read_Stepping_Motor_Angle(&Stepping_Motor,&huart6);
	vTaskDelay(5);
	Stepping_Motor.Motor_Address = 0x02;
	motor_angle0x02 = Read_Stepping_Motor_Angle(&Stepping_Motor,&huart6);
	vTaskDelay(5);
	Stepping_Motor.Motor_Address = 0x03;
	motor_angle0x03 = Read_Stepping_Motor_Angle(&Stepping_Motor,&huart6);
	vTaskDelay(5);
	Stepping_Motor.Motor_Address = 0x04;
	motor_angle0x04 = Read_Stepping_Motor_Angle(&Stepping_Motor,&huart6);
	average_motor_angle = (-motor_angle0x01 + motor_angle0x02 + abs(motor_angle0x03) - motor_angle0x04)*0.25;
	return average_motor_angle;
}

/*8.命令功能：电机激活函数，在正式给电机赋值之前，给电机赋一个速度为0的值，注意这里不能用广播地址。
这个函数的功能是为了解决电机指令卡死的问题。加了此函数后，即给四个电机第一次速度（实验表明：第二次以上电机
速度指令就不会有卡死的问题，可以尽情使用陀螺仪角度PID）*/
void Motor_Actived_Function(void)
{
	uint8_t temp_f[6] = {0};
	temp_f[1] = 0xF6;
	temp_f[5] = 0x6B;
	temp_f[0] = 0x01;
	HAL_UART_Transmit(&huart6,(uint8_t *)temp_f,6,0xffff);
	vTaskDelay(5);
	temp_f[0] = 0x02;
	HAL_UART_Transmit(&huart6,(uint8_t *)temp_f,6,0xffff);
	vTaskDelay(5);
	temp_f[0] = 0x03;
	HAL_UART_Transmit(&huart6,(uint8_t *)temp_f,6,0xffff);
	vTaskDelay(5);
	temp_f[0] = 0x04;
	HAL_UART_Transmit(&huart6,(uint8_t *)temp_f,6,0xffff);
	vTaskDelay(5);
}

/*9.命令功能：设置当前位置为零点，即下发该命令后，可以将闭环电机的当前电机位置清零*/
void Motor_Position_Set_Zero(void)
{
	uint8_t Command_Transmit_5[4] = {0x00,0x0A,0x6D,0x6B};
//	uint8_t time_1,time_2,time_3,time_4 = 0;
	Command_Transmit_5[0] = 0x01;
	HAL_UART_Transmit(&huart6,(uint8_t *)Command_Transmit_5,4,0xffff);
//	while(FLAG == 0)
//	{
//		time_1++;
//		if(time_1>10){
//			time_1 = 0;
//			HAL_UART_Transmit(&huart6,(uint8_t *)Command_Transmit_5,4,0xffff);
//		}
//		vTaskDelay(1);
//	}
//	FLAG = 0;
	vTaskDelay(10);
	Command_Transmit_5[0] = 0x02;
	HAL_UART_Transmit(&huart6,(uint8_t *)Command_Transmit_5,4,0xffff);
//	while(FLAG == 0)
//	{
//		time_2++;
//		if(time_2>10){
//			time_2 = 0;
//			HAL_UART_Transmit(&huart6,(uint8_t *)Command_Transmit_5,4,0xffff);
//		}
//		vTaskDelay(1);
//	}
//	FLAG = 0;
	vTaskDelay(10);
	Command_Transmit_5[0] = 0x03;
	HAL_UART_Transmit(&huart6,(uint8_t *)Command_Transmit_5,4,0xffff);
//	while(FLAG == 0)
//	{
//		time_3++;
//		if(time_3>10){
//			time_3 = 0;
//			HAL_UART_Transmit(&huart6,(uint8_t *)Command_Transmit_5,4,0xffff);
//		}
//		vTaskDelay(1);
//	}
	vTaskDelay(10);
	Command_Transmit_5[0] = 0x04;
	HAL_UART_Transmit(&huart6,(uint8_t *)Command_Transmit_5,4,0xffff);
//	while(FLAG == 0)
//	{
//		time_4++;
//		if(time_4>10){
//			time_4 = 0;
//			HAL_UART_Transmit(&huart6,(uint8_t *)Command_Transmit_5,4,0xffff);
//		}
//		vTaskDelay(1);
//	}
	vTaskDelay(10);
}
