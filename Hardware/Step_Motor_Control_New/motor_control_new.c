#include "motor_control_new.h"
#include "math.h"
#include "gyro_task.h"
float position = 0;
extern QueueHandle_t g_xQueue_gyro; /* 陀螺仪队列 */
struct My_Motor_Param_New my_motor_param_val_new = {0};

void Motor_Go_New(struct My_Motor_Param_New *Car_Param,uint8_t Dir,uint8_t Com_Mode,uint8_t Num_Mode)
{
	if(Num_Mode == 1)
		Stepping_Motor_New.All_Motor_Connect_New = 0x01;
	else 
		Stepping_Motor_New.All_Motor_Connect_New = 0x00;
	/*前进后退模式*/
	if(Dir == Forward){
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New + 1;//方向解算
		/*速度解算*/
		Stepping_Motor_New.Motor_Speed_New =Car_Param->Car_Speed_x + Car_Param->Car_Speed_y - Car_Param->Speed_Correct_Value_New;
		/*当速度小于0时（与速度校正值相减之后），使其等于0*/
		if(Car_Param->Car_Speed_x + Car_Param->Car_Speed_y < Car_Param->Speed_Correct_Value_New)
			Stepping_Motor_New.Motor_Speed_New = 0;//0
		/*当速度大于200转/分钟时，使其等于200*/
		if(Stepping_Motor_New.Motor_Speed_New > 300)
			Stepping_Motor_New.Motor_Speed_New = 300;
		/*电机1和2的转动方向一致*/
		Stepping_Motor_New.Motor_Address_New = 0x01;
		if(Com_Mode == Transmit_Speed)//选择速度模式
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)//选择速度、位置模式
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);

		Stepping_Motor_New.Motor_Address_New = 0x02;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		/****************************************************************/
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New; 
		Stepping_Motor_New.Motor_Speed_New =Car_Param->Car_Speed_x - Car_Param->Car_Speed_y + Car_Param->Speed_Correct_Value_New;
		if(Car_Param->Car_Speed_x - Car_Param->Car_Speed_y < -Car_Param->Speed_Correct_Value_New)
			Stepping_Motor_New.Motor_Speed_New = 0;
		if(Stepping_Motor_New.Motor_Speed_New > 300)
			Stepping_Motor_New.Motor_Speed_New = 300;
		
		Stepping_Motor_New.Motor_Address_New = 0x03;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		Stepping_Motor_New.Motor_Address_New = 0x04;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Num_Mode == 1)
			All_Motor_Syn();//所有电机同时运转
	}
	if(Dir == Go_Left_Right){
		/*保留左右移动的功能，但是只是在移动距离很小的情况下使用，因此不加以校正*/
		Stepping_Motor_New.Motor_Speed_New = Car_Param->Car_Speed_y;
		
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New;
		Stepping_Motor_New.Motor_Address_New = 0x01;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		Stepping_Motor_New.Motor_Address_New = 0x04;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		/****************************************/
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New + 1;
		Stepping_Motor_New.Motor_Address_New = 0x02;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);

		Stepping_Motor_New.Motor_Address_New = 0x03;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Num_Mode == 1)
			All_Motor_Syn();
	
		/*******************************************/
	}
	if(Dir == Behind)
	{
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New + 1;//方向解算
		/*速度解算*/
		Stepping_Motor_New.Motor_Speed_New =Car_Param->Car_Speed_x - Car_Param->Car_Speed_y + Car_Param->Speed_Correct_Value_New;
		/*当速度小于0时（与速度校正值相减之后），使其等于0*/
		if(Car_Param->Car_Speed_x + Car_Param->Car_Speed_y < Car_Param->Speed_Correct_Value_New)
			Stepping_Motor_New.Motor_Speed_New = 5;//0
		/*当速度大于200转/分钟时，使其等于200*/
		if(Stepping_Motor_New.Motor_Speed_New > 300)
			Stepping_Motor_New.Motor_Speed_New = 300;
		/*电机1和2的转动方向一致*/
		Stepping_Motor_New.Motor_Address_New = 0x01;
		if(Com_Mode == Transmit_Speed)//选择速度模式
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)//选择速度、位置模式
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);

		Stepping_Motor_New.Motor_Address_New = 0x02;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		/****************************************************************/
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New; 
		Stepping_Motor_New.Motor_Speed_New =Car_Param->Car_Speed_x + Car_Param->Car_Speed_y - Car_Param->Speed_Correct_Value_New;
		if(Car_Param->Car_Speed_x - Car_Param->Car_Speed_y < -Car_Param->Speed_Correct_Value_New)
			Stepping_Motor_New.Motor_Speed_New = 0;
		if(Stepping_Motor_New.Motor_Speed_New > 300)
			Stepping_Motor_New.Motor_Speed_New = 300;
		
		Stepping_Motor_New.Motor_Address_New = 0x03;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		Stepping_Motor_New.Motor_Address_New = 0x04;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Num_Mode == 1)
			All_Motor_Syn();//所有电机同时运转
	}
	if(Dir == Left_Behind){
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New+1 ;//方向解算
		/*速度解算*/
		Stepping_Motor_New.Motor_Speed_New =Car_Param->Car_Speed_x + Car_Param->Car_Speed_y;
		/*当速度小于0时（与速度校正值相减之后），使其等于0*/
		if(Car_Param->Car_Speed_x + Car_Param->Car_Speed_y < Car_Param->Speed_Correct_Value_New)
		/*当速度大于200转/分钟时，使其等于200*/
		if(Stepping_Motor_New.Motor_Speed_New > 300)
			Stepping_Motor_New.Motor_Speed_New = 300;
		/*电机1和2的转动方向一致*/
		Stepping_Motor_New.Motor_Address_New = 0x02;
		if(Com_Mode == Transmit_Speed)//选择速度模式
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)//选择速度、位置模式
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New;
		Stepping_Motor_New.Motor_Address_New = 0x04;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		/****************************************************************/
		
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New; 
		//Stepping_Motor_New.Motor_Speed_New =Car_Param->Car_Speed_x - Car_Param->Car_Speed_y;
		Stepping_Motor_New.Motor_Speed_New = 0;
		Stepping_Motor_New.Motor_Position_New = 0;
		if(Car_Param->Car_Speed_x - Car_Param->Car_Speed_y < -Car_Param->Speed_Correct_Value_New)
			Stepping_Motor_New.Motor_Speed_New = 0;
		if(Stepping_Motor_New.Motor_Speed_New > 300)
			Stepping_Motor_New.Motor_Speed_New = 300;
		
		Stepping_Motor_New.Motor_Address_New = 0x03;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		Stepping_Motor_New.Motor_Address_New = 0x01;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Num_Mode == 1)
			All_Motor_Syn();//所有电机同时运转
	}
	if(Dir == Left_Forward){
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New+1;//方向解算
		/*速度解算*/
		Stepping_Motor_New.Motor_Speed_New =Car_Param->Car_Speed_x + Car_Param->Car_Speed_y ;
		/*当速度小于0时（与速度校正值相减之后），使其等于0*/
		if(Car_Param->Car_Speed_x + Car_Param->Car_Speed_y < Car_Param->Speed_Correct_Value_New)
			Stepping_Motor_New.Motor_Speed_New = 0;
		/*当速度大于200转/分钟时，使其等于200*/
		if(Stepping_Motor_New.Motor_Speed_New > 300)
			Stepping_Motor_New.Motor_Speed_New = 300;
		
		Stepping_Motor_New.Motor_Address_New = 0x01;
		if(Com_Mode == Transmit_Speed)//选择速度模式
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)//选择速度、位置模式
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New;
		Stepping_Motor_New.Motor_Address_New = 0x03;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		/****************************************************************/
		Stepping_Motor_New.Motor_Direction_New = Car_Param->Car_Direction_New; 
		//Stepping_Motor_New.Motor_Speed_New =Car_Param->Car_Speed_x - Car_Param->Car_Speed_y + Car_Param->Speed_Correct_Value_New;
		Stepping_Motor_New.Motor_Speed_New =0;
		Stepping_Motor_New.Motor_Position_New = 0;
		
		if(Car_Param->Car_Speed_x - Car_Param->Car_Speed_y < -Car_Param->Speed_Correct_Value_New)
			Stepping_Motor_New.Motor_Speed_New = 0;
		if(Stepping_Motor_New.Motor_Speed_New > 300)
			Stepping_Motor_New.Motor_Speed_New = 300;
		
		Stepping_Motor_New.Motor_Address_New = 0x02;
		
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		Stepping_Motor_New.Motor_Address_New = 0x04;
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Num_Mode == 1)
			All_Motor_Syn();//所有电机同时运转
	}
}

void Motor_Turn_New(uint8_t Turn_Mode,uint8_t Com_Mode,uint16_t Turn_Speed,uint32_t Turn_Angle)
{
	
	
		Stepping_Motor_New.All_Motor_Connect_New = 0x01;
		if(Turn_Mode == Turn_Left)
			Stepping_Motor_New.Motor_Direction_New = 1;
		if(Turn_Mode == Turn_Right)
			Stepping_Motor_New.Motor_Direction_New = 0;
		
		Stepping_Motor_New.Motor_Speed_New = Turn_Speed;
		Stepping_Motor_New.Motor_Position_New = Turn_Angle;
		Stepping_Motor_New.Motor_Address_New = 0x01;
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		Stepping_Motor_New.Motor_Address_New = 0x02;
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		Stepping_Motor_New.Motor_Address_New = 0x03;
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		
		Stepping_Motor_New.Motor_Address_New = 0x04;
		if(Com_Mode == Transmit_Speed_Pulse)
			Motor_Speed_Pulse_Control_New(&Stepping_Motor_New,&Huart_Handler);
		if(Com_Mode == Transmit_Speed)
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		All_Motor_Syn();
	
}

/*停下来并定位校正过程:此过程初步确定为仅在小车的与车道平行时开启，
因此Motor_Go和Motor_Correct的切换标志可以考虑为：陀螺仪的角度小于一定的范围或者摄像头找到中线。
定位校正过程可以是左右校正和前后校正，只支持“发速度和脉冲模式”*/
void Motor_Correct(uint8_t Correct_Mode)
{
	uint16_t SPEED_X = 0;
	uint16_t SPEED_Y = 0;
	/*X_Correct前后误差*/
	if(Correct_Mode == X_Correct){
		Stepping_Motor_New.Motor_Acceleration_New = 300;
		SPEED_X = (uint16_t)(fabs(Get_Position_From_Error(X_Measure,X_Correct)));
		
		if(SPEED_X<5&&SPEED_X>0){
		Stepping_Motor_New.Motor_Speed_New  = 3;
		}
		else 
		Stepping_Motor_New.Motor_Speed_New  = 4;
		
		if(X_Measure > 0){
			Stepping_Motor_New.Motor_Direction_New = 0;
			Stepping_Motor_New.Motor_Address_New = 0x01;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			Stepping_Motor_New.Motor_Address_New = 0x02;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			
			Stepping_Motor_New.Motor_Direction_New = 1;
			Stepping_Motor_New.Motor_Address_New = 0x03;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			Stepping_Motor_New.Motor_Address_New = 0x04;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		}
		else{
			Stepping_Motor_New.Motor_Direction_New = 1;
			Stepping_Motor_New.Motor_Address_New = 0x01;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			Stepping_Motor_New.Motor_Address_New = 0x02;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			
			Stepping_Motor_New.Motor_Direction_New = 0;
			Stepping_Motor_New.Motor_Address_New = 0x03;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			Stepping_Motor_New.Motor_Address_New = 0x04;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		}
	}
	/*Y_Correct左右误差*/
	if(Correct_Mode == Y_Correct){
		Stepping_Motor_New.Motor_Acceleration_New = 300;
		
		SPEED_Y= (uint16_t)fabs(Get_Position_From_Error(Y_Measure,Y_Correct));
		
		if(SPEED_Y<5&&SPEED_Y>0){
		Stepping_Motor_New.Motor_Speed_New  = 3;
		}
		else 
		Stepping_Motor_New.Motor_Speed_New  = 4;
		
		if(Y_Measure > 0){
			Stepping_Motor_New.Motor_Direction_New = 1;
			Stepping_Motor_New.Motor_Address_New = 0x01;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			Stepping_Motor_New.Motor_Address_New = 0x04;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			
			Stepping_Motor_New.Motor_Direction_New = 0;
			Stepping_Motor_New.Motor_Address_New = 0x02;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			Stepping_Motor_New.Motor_Address_New = 0x03;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		}
		else{
			Stepping_Motor_New.Motor_Direction_New = 0;
			Stepping_Motor_New.Motor_Address_New = 0x01;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			Stepping_Motor_New.Motor_Address_New = 0x04;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			
			Stepping_Motor_New.Motor_Direction_New = 1;
			Stepping_Motor_New.Motor_Address_New = 0x02;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
			Stepping_Motor_New.Motor_Address_New = 0x03;
			Motor_Speed_Control_New(&Stepping_Motor_New,&Huart_Handler);
		}
	}
}

/*函数功能：配合定位校正使用，从摄像头返回的误差值算出需要向电机发送的脉冲值，
从而使小车前后左右移动校正，这里需要用到PID计算，前后校正和左右校正的PID不能一样*/
float Get_Position_From_Error(float Position_Error,uint8_t Correct_Mode)
{
	
	if(Correct_Mode == X_Correct){
		X_Correct_Position_PID.target = 0;
		X_Correct_Position_PID.measure = Position_Error;
		position = Position_PID(&X_Correct_Position_PID,&X_Correct_Param_PID);
	}
	
	if(Correct_Mode == Y_Correct){
		Y_Correct_Position_PID.target = 0;
		Y_Correct_Position_PID.measure = Position_Error;
		position = Position_PID(&Y_Correct_Position_PID,&Y_Correct_Param_PID);
	}
	
	return position;
}

float Get_Correct_Speed(float Angle_Target)
{
	struct Gyro_Attitude get_attitude;
	xQueueReset(g_xQueue_gyro);		
	xQueueReceive(g_xQueue_gyro, &get_attitude, portMAX_DELAY);
	
	float Correct_Speed = 0;
	float temp_target_angle = 0;
	Gyro_Correct_Position_PID.target = Angle_Target;
	//temp_target_angle = Angle_Target - Angle_Error;
	temp_target_angle = Angle_Target - get_attitude.yaw;
	//temp_target_angle = Angle_Target - attitude.yaw;
	if(temp_target_angle > 180) 
		Gyro_Correct_Position_PID.target = Angle_Target - 360;
	if(temp_target_angle < -180)
		Gyro_Correct_Position_PID.target = Angle_Target + 360;	
	Gyro_Correct_Position_PID.measure = get_attitude.yaw;
	//Gyro_Correct_Position_PID.measure = attitude.yaw;
	Correct_Speed = Position_PID(&Gyro_Correct_Position_PID,&Gyro_Correct_Param_PID);
	return Correct_Speed;
}

void Motor_Up_Down(uint8_t Dir,uint16_t Speed,uint32_t Motor_Pulse)
{
	if(Dir == MOTOR_UP)
		Stepping_Motor_New.Motor_Direction_New = 0;
	if(Dir == MOTOR_DOWN)
		Stepping_Motor_New.Motor_Direction_New = 1;
	
	Stepping_Motor_New.Motor_Acceleration_New = 300;
	Stepping_Motor_New.Motor_Speed_New = Speed;
	Stepping_Motor_New.Motor_Position_New = Motor_Pulse;
	Stepping_Motor_New.Motor_Address_New = 0x05;
	Stepping_Motor_New.All_Motor_Connect_New = 0x00;
	Stepping_Motor_New.Check_Byte_New = 0x6B;
	Motor_Speed_Pulse_Control_U5(&Stepping_Motor_New);
}

float speed = 0;
float Get_Speed_From_Error(float dis_error)
{
	X_Correct_Position_PID.target = 0;
	X_Correct_Position_PID.measure = dis_error;
	speed = Position_PID(&X_Correct_Position_PID,&X_Correct_Param_PID);
	return speed;
}
/*形参：当前的坐标点。根据坐标点计算出当前位置与目标的直线距离，代入PID中运算，输出速度，速度
再分解为Vx和Vy两个方向的速度，四个轮子最后对这两个速度解算即可得出每个轮子的速度*/
float dis_to_aim = 0;
float speed_all = 0;
float speed_vx = 0;
float speed_vy = 0;
float speed_angle = 0;
float last_speed_x = 5;
float last_speed_y = 5;
/*
			x < 320   y<240 右上
			x < 320   y>240	左上
			x > 320   y<240	右下
			x > 320   y>240	左下
*/
uint16_t temp_speed_x_y,temp_speed_x_cut_y = 0;
void Car_Correct(float x,float y,uint8_t select_speed)
{
	float C_p = 0;
	dis_to_aim = sqrt(pow((x-the_center_x),2) + pow((y-the_center_y),2));//dis_to_aim > 0
	speed_all = fabs(Get_Speed_From_Error(dis_to_aim));//speed_all > 0
	speed_angle = fabs(atan((y - the_center_y)/ (x-the_center_x)));    //speed_angle的取值为0~pi/2
	
	speed_vx = speed_all * cos(speed_angle);
	/*这里的0不是绝对的，应该是设定的目标值*/
	if(x < the_center_x)
		speed_vx = -speed_vx;
	speed_vy = speed_all * sin(speed_angle);
	if(y < the_center_y)
		speed_vy = -speed_vy;
	
	temp_speed_x_y = (uint16_t)fabs(speed_vx + speed_vy);
	temp_speed_x_cut_y = (uint16_t)fabs(speed_vx - speed_vy);
	
	if(fabs(speed_vx + speed_vy)<7 || fabs(speed_vx - speed_vy)<7)
	{
//		speed_vx = last_speed_x;
//        speed_vy = last_speed_y;	
		if(fabs(speed_vx + speed_vy)>fabs(speed_vx - speed_vy))//大于的情况
		{
			if(fabs(speed_vx - speed_vy)>=0.1)
            {
				C_p = fabs(speed_vx + speed_vy)/fabs(speed_vx - speed_vy);
				temp_speed_x_cut_y = 2;
				temp_speed_x_y = C_p/2;
			}
			else
			{
				temp_speed_x_y = 4;
				temp_speed_x_cut_y = 0;
			}
		}
		else if((fabs(speed_vx + speed_vy))<(fabs(speed_vx - speed_vy)))//小于的情况
		{
			if(fabs(speed_vx + speed_vy)>=0.1)
            {
				C_p = fabs(speed_vx + speed_vy)/fabs(speed_vx - speed_vy);
				temp_speed_x_y  = 2;
				temp_speed_x_cut_y= 2/C_p;
			}
			else
			{
				temp_speed_x_y = 0;
				temp_speed_x_cut_y = 4;
			}
		}
		else//等于的情况
		{
			temp_speed_x_y = 4;
			temp_speed_x_cut_y = 4;
		}
	}
	Stepping_Motor_New.Motor_Acceleration_New = 100;
	Stepping_Motor_New.All_Motor_Connect_New = 0x01;
//		switch (select_speed)
//	{
//		case 4:
//			Stepping_Motor_New.Motor_Speed_New = temp_speed_x_y*1.4;//实验室测1.8
//			break;
//		case 2:
//			Stepping_Motor_New.Motor_Speed_New = temp_speed_x_y*1.4;//实验室测 1.8
//			break;
//		case 3:
//			Stepping_Motor_New.Motor_Speed_New = temp_speed_x_y*1.35;
//			break;
//	}
	Stepping_Motor_New.Motor_Speed_New = temp_speed_x_y*1.45;//1.2
	if(speed_vx + speed_vy > 0){
		Stepping_Motor_New.Motor_Direction_New = 1;
		Stepping_Motor_New.Motor_Address_New = 0x02;
		Motor_Speed_Control_New(&Stepping_Motor_New,&huart6);
		
		Stepping_Motor_New.Motor_Direction_New = 0;
		Stepping_Motor_New.Motor_Address_New = 0x04;
		Motor_Speed_Control_New(&Stepping_Motor_New,&huart6);
	}	
	else{
		Stepping_Motor_New.Motor_Direction_New = 0;
		Stepping_Motor_New.Motor_Address_New = 0x02;
		Motor_Speed_Control_New(&Stepping_Motor_New,&huart6);
		
		Stepping_Motor_New.Motor_Direction_New = 1;
		Stepping_Motor_New.Motor_Address_New = 0x04;
		Motor_Speed_Control_New(&Stepping_Motor_New,&huart6);
	}	
		
	//Stepping_Motor_New.Motor_Speed_New = temp_speed_x_cut_y*1;//1.2
	if(speed_vx - speed_vy > 0){
		Stepping_Motor_New.Motor_Direction_New = 1;
		Stepping_Motor_New.Motor_Address_New = 0x01;
		Motor_Speed_Control_New(&Stepping_Motor_New,&huart6);
		
		Stepping_Motor_New.Motor_Direction_New = 0;
		Stepping_Motor_New.Motor_Address_New = 0x03;
		Motor_Speed_Control_New(&Stepping_Motor_New,&huart6);
	}
	else{
		Stepping_Motor_New.Motor_Direction_New = 0;
		Stepping_Motor_New.Motor_Address_New = 0x01;
		Motor_Speed_Control_New(&Stepping_Motor_New,&huart6);
		
		Stepping_Motor_New.Motor_Direction_New = 1;
		Stepping_Motor_New.Motor_Address_New = 0x03;
		Motor_Speed_Control_New(&Stepping_Motor_New,&huart6);
	}
	
	All_Motor_Syn();
	
//	last_speed_x = speed_vx;
//	last_speed_y = speed_vy;
}
