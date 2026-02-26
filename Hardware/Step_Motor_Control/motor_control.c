#include "motor_control.h"
#include "usart.h"
float X_Measure_Value = 0;
float Y_Measure_Value = 0;
struct My_Motor_Param my_motor_param_val = {0};

/*这份文件是Emm_42旧驱动的电机控制文件，可以不看*/

/*小车行驶过程：此过程初步确定仅对角度校正（陀螺仪或摄像头）。
对校正的反馈数据有两种处理方法：1.获取偏离的角度之后，算出对应的旋转线速度，运用麦轮的解算公式补偿速度
2.获取偏离的角度之后，通过PID调出补偿的速度*/
/*Mode为设置前后移动或左右移动*/
void Motor_Go(struct My_Motor_Param *Car_Param,uint8_t Dir,uint8_t Mode)
{
	if(Dir == Go_Forward_Behind){
		Stepping_Motor.Motor_Direction = Car_Param->Car_Direction;
		Stepping_Motor.Motor_Speed = Car_Param->Expect_Car_Speed_x + Car_Param->Expect_Car_Speed_y - Car_Param->Speed_Correct_Value;
		if(Car_Param->Expect_Car_Speed_x + Car_Param->Expect_Car_Speed_y < Car_Param->Speed_Correct_Value)
			Stepping_Motor.Motor_Speed = 0;
		if(Stepping_Motor.Motor_Speed > 200)
			Stepping_Motor.Motor_Speed = 200;
		
		Stepping_Motor.Motor_Address = 0x01;
		if(Mode == Transmit_Speed)
			Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
		if(Mode == Transmit_Speed_Pulse)
			Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);

		Stepping_Motor.Motor_Address = 0x02;
		if(Mode == Transmit_Speed)
			Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
		if(Mode == Transmit_Speed_Pulse)
			Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
		
		Stepping_Motor.Motor_Direction = Car_Param->Car_Direction + 1; 
		Stepping_Motor.Motor_Speed = Car_Param->Expect_Car_Speed_x - Car_Param->Expect_Car_Speed_y + Car_Param->Speed_Correct_Value;
		if(Car_Param->Expect_Car_Speed_x - Car_Param->Expect_Car_Speed_y < -Car_Param->Speed_Correct_Value)
			Stepping_Motor.Motor_Speed = 0;
		
		if(Stepping_Motor.Motor_Speed > 200)
			Stepping_Motor.Motor_Speed = 200;
		
		Stepping_Motor.Motor_Address = 0x03;
		if(Mode == Transmit_Speed)
			Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
		if(Mode == Transmit_Speed_Pulse)
			Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
		
		Stepping_Motor.Motor_Address = 0x04;
		if(Mode == Transmit_Speed)
			Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
		if(Mode == Transmit_Speed_Pulse)
			Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
	}
	if(Dir == Go_Left_Right){
		/*保留左右移动的功能，但是只是在移动距离很小的情况下使用，因此不加以校正*/
		Stepping_Motor.Motor_Speed = Car_Param->Expect_Car_Speed_y;
		
		Stepping_Motor.Motor_Direction = Car_Param->Car_Direction + 1;
		Stepping_Motor.Motor_Address = 0x01;
		if(Mode == Transmit_Speed)
			Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
		if(Mode == Transmit_Speed_Pulse)
			Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
		
		Stepping_Motor.Motor_Address = 0x04;
		if(Mode == Transmit_Speed)
			Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
		if(Mode == Transmit_Speed_Pulse)
			Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
		/****************************************/
		Stepping_Motor.Motor_Direction = Car_Param->Car_Direction;
		Stepping_Motor.Motor_Address = 0x02;
		if(Mode == Transmit_Speed)
			Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
		if(Mode == Transmit_Speed_Pulse)
			Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);

		Stepping_Motor.Motor_Address = 0x03;
		if(Mode == Transmit_Speed)
			Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
		if(Mode == Transmit_Speed_Pulse)
			Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
		/*******************************************/
	}
}

/*Com_Mode为发送命令模式，支持只发速度和既发速度又发脉冲；注意只发速度模式需要配合陀螺仪角度停止*/
void Motor_Turn(uint8_t Turn_Mode,uint8_t Com_Mode,uint16_t Turn_Speed,uint32_t Turn_Pulse)
{
	/*根据电机的镜像和麦轮的解算方向，可以知道：左转和右转的时候四个轮子的转动方向是一致的，可以广播*/
	if(Turn_Mode == Turn_Left)
		Stepping_Motor.Motor_Direction = 0;
	if(Turn_Mode == Turn_Right)
		Stepping_Motor.Motor_Direction = 1;
	
	Stepping_Motor.Motor_Speed = Turn_Speed;
	Stepping_Motor.Pulse_Number = Turn_Pulse;
	Stepping_Motor.Motor_Address = 0x01;
	if(Com_Mode == Transmit_Speed_Pulse)
		Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
	if(Com_Mode == Transmit_Speed)
		Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
	
	Stepping_Motor.Motor_Address = 0x02;
	if(Com_Mode == Transmit_Speed_Pulse)
		Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
	if(Com_Mode == Transmit_Speed)
		Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
	
	Stepping_Motor.Motor_Address = 0x03;
	if(Com_Mode == Transmit_Speed_Pulse)
		Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
	if(Com_Mode == Transmit_Speed)
		Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
	
	Stepping_Motor.Motor_Address = 0x04;
	if(Com_Mode == Transmit_Speed_Pulse)
		Control_Stepping_Motor_Speed_Pulse(&Stepping_Motor,&Huart_Handler);
	if(Com_Mode == Transmit_Speed)
		Control_Stepping_Motor_Speed(&Stepping_Motor,&Huart_Handler);
}


