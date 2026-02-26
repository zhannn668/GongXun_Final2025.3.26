#include "usart_com_new.h"
/*此文件是向电机串口发送的基本命令*/
struct Stepping_Motor_Param_New Stepping_Motor_New = {0,0,0,0,0,0,0x01,0x6B};
float Motor_Position_New = 0;
/*速度模式控制*/
void Motor_Speed_Control_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t motor_speed_new[8] = {0};
	
	motor_speed_new[0] = Stepping_Motor_Wheel->Motor_Address_New;
	motor_speed_new[1] = 0xF6;
	Receive_Byte = 0xF6;
	if(Stepping_Motor_Wheel->Motor_Direction_New > 1)
		Stepping_Motor_Wheel->Motor_Direction_New = 0;
	motor_speed_new[2] = Stepping_Motor_Wheel->Motor_Direction_New; 
	
	motor_speed_new[3] = Stepping_Motor_Wheel->Motor_Speed_New >> 8;
	motor_speed_new[4] = (uint8_t)Stepping_Motor_Wheel->Motor_Speed_New;
	
	motor_speed_new[5] = Stepping_Motor_Wheel->Motor_Acceleration_New;
	
	motor_speed_new[6] = Stepping_Motor_Wheel->All_Motor_Connect_New;
	motor_speed_new[7] = 0x6B;
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_speed_new,8,0xffff);
	uint8_t time1_new = 0;
	while(FLAG_NEW == 0)
	{
		time1_new++;
		if(time1_new>10){
			time1_new = 0;
			HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_speed_new,8,0xffff);/*保护措施：如果10ms还没有返回值，
			为了避免卡死在这个循环里，再发一次命令给电机*/
		}
		vTaskDelay(1);
	}
	FLAG_NEW = 0;
	Receive_Byte = 0;
}

/*直通位置模式控制,这条命令表示以最快的速度运动到相对当前位置角度的-3600.0°(需要自己设置)的位置上，
就是在当前位置的基础上以最快的速度再转 10 圈。*/
void Motor_Pulse_Control_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t motor_pulse_new[10] = {0};
	uint32_t ten_Pulse = 0;
	
	motor_pulse_new[0] = Stepping_Motor_Wheel->Motor_Address_New;
	motor_pulse_new[1] = 0xFA;
	Receive_Byte = 0xFA;
	if(Stepping_Motor_Wheel->Motor_Direction_New > 1)
		Stepping_Motor_Wheel->Motor_Direction_New = 0;
	motor_pulse_new[2] = Stepping_Motor_Wheel->Motor_Direction_New;
	
	ten_Pulse = Stepping_Motor_Wheel->Motor_Position_New * 10;
	motor_pulse_new[3] = ten_Pulse>>24;
	motor_pulse_new[4] = (uint8_t)(ten_Pulse>>16);
	motor_pulse_new[5] = (uint8_t)(ten_Pulse>>8);
	motor_pulse_new[6] = (uint8_t)(ten_Pulse);
	
	motor_pulse_new[7] = Stepping_Motor_Wheel->Motor_Rel_Abs_Position_New;
	motor_pulse_new[8] = Stepping_Motor_Wheel->All_Motor_Connect_New;
	motor_pulse_new[9] = 0x6B;
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_pulse_new,10,0xffff);
	
	uint8_t time2_new = 0;
	while(FLAG_NEW == 0)
	{
		time2_new++;
		if(time2_new>10){
			time2_new = 0;
			HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_pulse_new,10,0xffff);
		}
		vTaskDelay(1);
	}
	FLAG_NEW = 0;
}

/*直通位置限速模式控制*/
void Motor_Speed_Pulse_Control_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t motor_speed_pulse_new[13] = {0};

	motor_speed_pulse_new[0] = Stepping_Motor_Wheel->Motor_Address_New;
	motor_speed_pulse_new[1] = 0xFD;
	Receive_Byte = 0xFD;
	if(Stepping_Motor_Wheel->Motor_Direction_New > 1)
		Stepping_Motor_Wheel->Motor_Direction_New = 0;
	motor_speed_pulse_new[2] = Stepping_Motor_Wheel->Motor_Direction_New;
	
	motor_speed_pulse_new[3] = Stepping_Motor_Wheel->Motor_Speed_New >> 8;
	motor_speed_pulse_new[4] = (uint8_t)Stepping_Motor_Wheel->Motor_Speed_New;
	
	motor_speed_pulse_new[5] = Stepping_Motor_Wheel->Motor_Acceleration_New;
	
	motor_speed_pulse_new[6] = Stepping_Motor_Wheel->Motor_Position_New>>24;
	motor_speed_pulse_new[7] = Stepping_Motor_Wheel->Motor_Position_New>>16;
	motor_speed_pulse_new[8] = Stepping_Motor_Wheel->Motor_Position_New>>8;
	motor_speed_pulse_new[9] = (uint8_t)Stepping_Motor_Wheel->Motor_Position_New;
	
	motor_speed_pulse_new[10] = Stepping_Motor_Wheel->Motor_Rel_Abs_Position_New;
	motor_speed_pulse_new[11] = Stepping_Motor_Wheel->All_Motor_Connect_New;
	motor_speed_pulse_new[12] = 0x6B;
	
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_speed_pulse_new,13,0xffff);
	uint8_t time3_new = 0;
	while(FLAG_NEW == 0)
	{
		time3_new++;
		if(time3_new>10){
			time3_new = 0;
			HAL_UART_Transmit(Usart_Handle,(uint8_t *)motor_speed_pulse_new,13,0xffff);
		}
		vTaskDelay(1);
	}
	FLAG_NEW = 0;
}

/*电机立刻停止*/
void Motor_Stop(void)
{
	uint8_t motor_stop[5] = {0};
	
	motor_stop[1] = 0xFE;
	Receive_Byte = 0xFE;
	motor_stop[2] = 0x98;
	motor_stop[3] = 0x00;//01
	motor_stop[4] = 0x6B;

	motor_stop[0] = 0x01;
	Stepping_Motor_New.Motor_Address_New = 0x01;
	HAL_UART_Transmit(&huart6,(uint8_t *)motor_stop,5,0xffff);
	uint8_t t0 = 0;
	while(FLAG_NEW == 0){
		t0++;
		if(t0>10){
			t0 = 0;
			HAL_UART_Transmit(&huart6,(uint8_t *)motor_stop,5,0xffff);
		}
		vTaskDelay(1);
	}
	FLAG_NEW = 0;
	motor_stop[0] = 0x02;
	Stepping_Motor_New.Motor_Address_New = 0x02;
	HAL_UART_Transmit(&huart6,(uint8_t *)motor_stop,5,0xffff);
	uint8_t t1 = 0;
	while(FLAG_NEW == 0){
		t1++;
		if(t1>10){
			t1 = 0;
			HAL_UART_Transmit(&huart6,(uint8_t *)motor_stop,5,0xffff);
		}
		vTaskDelay(1);
	}
	FLAG_NEW = 0;
	
	motor_stop[0] = 0x03;
	Stepping_Motor_New.Motor_Address_New = 0x03;
	HAL_UART_Transmit(&huart6,(uint8_t *)motor_stop,5,0xffff);
	uint8_t t2 = 0;
	while(FLAG_NEW == 0){
		t2++;
		if(t2>10){
			t2 = 0;
			HAL_UART_Transmit(&huart6,(uint8_t *)motor_stop,5,0xffff);
		}
		vTaskDelay(1);
	}
	FLAG_NEW = 0;
	
	motor_stop[0] = 0x04;
	Stepping_Motor_New.Motor_Address_New = 0x04;
	HAL_UART_Transmit(&huart6,(uint8_t *)motor_stop,5,0xffff);
	uint8_t t3 = 0;
	while(FLAG_NEW == 0){
		t3++;
		if(t3>10){
			t3 = 0;
			HAL_UART_Transmit(&huart6,(uint8_t *)motor_stop,5,0xffff);
		}
		vTaskDelay(1);
	}
	FLAG_NEW = 0;
	All_Motor_Syn();

}

/*将当前的位置角度清零，IF_0x05--不同的模式为不同的电机角度清零*/
void Motor_Position_Set_0_New(uint8_t IF_0x05)
{
	uint8_t set_0[4] = {0};

	set_0[1] = 0x0A;
	Receive_Byte = 0x0A;
	set_0[2] = 0x6D;
	set_0[3] = 0x6B;
	/*IF_0x05 == 1 --将龙门吊电机角度清零*/
	if(IF_0x05){
		set_0[0] = 0x05;
		HAL_UART_Transmit(&huart6,(uint8_t *)set_0,4,0xffff);
	}
	/*IF_0x05 == 0 --将轮子电机角度清零*/
	else{
		set_0[0] = 0x01;
		Stepping_Motor_New.Motor_Address_New = 0x01;
		HAL_UART_Transmit(&huart6,(uint8_t *)set_0,4,0xffff);
		uint8_t t0 = 0;
		while(FLAG_NEW == 0){
			t0++;
			if(t0>10){
				t0 = 0;
				HAL_UART_Transmit(&huart6,(uint8_t *)set_0,4,0xffff);
			}
			vTaskDelay(1);
		}
		FLAG_NEW = 0;
		
		set_0[0] = 0x02;
		Stepping_Motor_New.Motor_Address_New = 0x02;
		HAL_UART_Transmit(&huart6,(uint8_t *)set_0,4,0xffff);
		uint8_t t1 = 0;
		while(FLAG_NEW == 0){
			t1++;
			if(t1>10){
				t1 = 0;
				HAL_UART_Transmit(&huart6,(uint8_t *)set_0,4,0xffff);
			}
			vTaskDelay(1);
		}
		FLAG_NEW = 0;
		
		set_0[0] = 0x03;
		Stepping_Motor_New.Motor_Address_New = 0x03;
		HAL_UART_Transmit(&huart6,(uint8_t *)set_0,4,0xffff);
		uint8_t t2 = 0;
		while(FLAG_NEW == 0){
			t2++;
			if(t2>10){
				t2 = 0;
				HAL_UART_Transmit(&huart6,(uint8_t *)set_0,4,0xffff);
			}
			vTaskDelay(1);
		}
		FLAG_NEW = 0;
		
		set_0[0] = 0x04;
		Stepping_Motor_New.Motor_Address_New = 0x04;
		HAL_UART_Transmit(&huart6,(uint8_t *)set_0,4,0xffff);
		uint8_t t3 = 0;
		while(FLAG_NEW == 0){
			t3++;
			if(t3>10){
				t3 = 0;
				HAL_UART_Transmit(&huart6,(uint8_t *)set_0,4,0xffff);
			}
			vTaskDelay(1);
		}
		FLAG_NEW = 0;
	}
}

/*多电机同步函数：当电机启用了多机模式之后，需要在最后使用此函数，所有电机才可以动*/
void All_Motor_Syn(void)
{
	uint8_t all_motor_syn[4] = {0x00,0xFF,0x66,0x6B};
	HAL_UART_Transmit(&huart6,(uint8_t *)all_motor_syn,4,0xffff);
}

/*电机角度读取函数：注意，要读取四个轮子电机，串口参数传入huart6;要读取龙门吊电机，串口参数传入huart5*/
float Read_Motor_Real_Position_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t Com_Transmit[3] = {0,0x36,0x6B};
	int32_t Temp_Position = 0;
    Motor_Position_New = 0;
	Com_Transmit[0] = Stepping_Motor_Wheel->Motor_Address_New;
	Receive_Byte = 0x36;
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)Com_Transmit,3,0xffff);
	uint8_t time = 0;
	while(Receive_Byte == 0x36){
		time++;
		if(time > 10){
			time = 0;
			HAL_UART_Transmit(Usart_Handle,(uint8_t *)Com_Transmit,3,0xffff);
		}
		vTaskDelay(1);
	}
	
	Temp_Position = (int32_t)(((int32_t)Command_Receive_New[3]<<24)|
							  ((int32_t)Command_Receive_New[4]<<16)|
							  ((int32_t)Command_Receive_New[5]<<8) |
							  ((int32_t)Command_Receive_New[6]<<0));
	/*Command_Receive_New[2] == 0x01表示为负角度，在解算出来的角度前加负号*/
	//一号轮子正方向是ccw，很奇怪他返回的是负值
	if(Command_Receive_New[2] == 0x01)
		Temp_Position = -Temp_Position;
	Motor_Position_New = Temp_Position * 0.0055;
	for(uint8_t temp = 0; temp < 8 ;temp++)
		Command_Receive_New[temp] = 0;
	return Motor_Position_New;
}

uint16_t Read_Motor_Real_Speed_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle)
{
	uint8_t Com_Transmit[3] = {0,0x35,0x6B};
	int16_t Temp_Speed = 0;
    uint16_t Motor_Speed_New = 0;
	Com_Transmit[0] = Stepping_Motor_Wheel->Motor_Address_New;
	Receive_Byte = 0x35;
	HAL_UART_Transmit(Usart_Handle,(uint8_t *)Com_Transmit,3,0xffff);
	uint8_t time = 0;
	while(Receive_Byte == 0x35){
		time++;
		if(time > 10){
			time = 0;
			HAL_UART_Transmit(Usart_Handle,(uint8_t *)Com_Transmit,3,0xffff);
		}
		vTaskDelay(1);
	}
	
	Temp_Speed = (int16_t)(	  ((int16_t)Command_Receive_New[3]<<8) |
							  ((int16_t)Command_Receive_New[4]<<0));
	/*Command_Receive_New[2] == 0x01表示为负角度，在解算出来的角度前加负号*/
	//一号轮子正方向是ccw，很奇怪他返回的是负值
	if(Command_Receive_New[2] == 0x01)
		Temp_Speed = -Temp_Speed;
	Motor_Speed_New = Temp_Speed;
	for(uint8_t temp = 0; temp < 8 ;temp++)
		Command_Receive_New[temp] = 0;
	return Motor_Speed_New;
}
void Motor_Speed_Pulse_Control_U5(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel)
{
	uint8_t motor_speed_pulse_u5[12] = {0};
	uint16_t ten_Speed_2 = 0;
	uint32_t ten_Speed_Pulse = 0;
	motor_speed_pulse_u5[0] = Stepping_Motor_Wheel->Motor_Address_New;
	motor_speed_pulse_u5[1] = 0xFB;
	Receive_Byte = 0xFB;
	if(Stepping_Motor_Wheel->Motor_Direction_New > 1)
		Stepping_Motor_Wheel->Motor_Direction_New = 0;
	motor_speed_pulse_u5[2] = Stepping_Motor_Wheel->Motor_Direction_New;
	
	ten_Speed_2 = Stepping_Motor_Wheel->Motor_Speed_New * 10;
	motor_speed_pulse_u5[3] = ten_Speed_2>>8;
	motor_speed_pulse_u5[4] = (uint8_t)(ten_Speed_2);
	
	ten_Speed_Pulse = Stepping_Motor_Wheel->Motor_Position_New * 10;
	motor_speed_pulse_u5[5] = ten_Speed_Pulse>>24;
	motor_speed_pulse_u5[6] = (uint8_t)(ten_Speed_Pulse>>16);
	motor_speed_pulse_u5[7] = (uint8_t)(ten_Speed_Pulse>>8);
	motor_speed_pulse_u5[8] = (uint8_t)(ten_Speed_Pulse);
	
	motor_speed_pulse_u5[9] = Stepping_Motor_Wheel->Motor_Rel_Abs_Position_New;
	motor_speed_pulse_u5[10] = Stepping_Motor_Wheel->All_Motor_Connect_New;
	motor_speed_pulse_u5[11] = 0x6B;
	
	HAL_UART_Transmit(&huart4,(uint8_t *)motor_speed_pulse_u5,12,0xffff);
}
