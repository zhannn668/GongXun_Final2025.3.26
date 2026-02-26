#include "pid.h"

InitTypeDef_Position_PID X_Correct_Position_PID = {0};
InitTypeDef_Position_PID Y_Correct_Position_PID = {0};
InitTypeDef_Position_PID Gyro_Correct_Position_PID = {0};
InitTypeDef_Position_PID Gyro = {0};
InitTypeDef_Position_PID Vision = {0};

InitTypeDef_Param_PID X_Correct_Param_PID = {0};
InitTypeDef_Param_PID Y_Correct_Param_PID = {0};
InitTypeDef_Param_PID Gyro_Correct_Param_PID = {0};
InitTypeDef_Param_PID Gyro_Param = {0};
InitTypeDef_Param_PID Vision_Param = {0};

void PID_Init(void)
{
	X_Correct_Param_PID.Kp = 0.15;
	X_Correct_Param_PID.Ki = 0.004f;
	X_Correct_Param_PID.Kd = 0.15f;
	
	Y_Correct_Param_PID.Kp = 0.16;
	Y_Correct_Param_PID.Ki = 0.025f;
	Y_Correct_Param_PID.Kd = 0.2f;
	
	Gyro_Correct_Param_PID.Kp = 2.2;//5.5
	Gyro_Correct_Param_PID.Ki = 0;//0.0
	Gyro_Correct_Param_PID.Kd = 3;//1.5f
	
	Gyro_Param.Kp = 1.0;
	Gyro_Param.Ki = 0.0;
	Gyro_Param.Kd = 0.0;
}
/*位置式PID，带积分限幅*/
float Position_PID(InitTypeDef_Position_PID *Position_pid,InitTypeDef_Param_PID *Param_PID)
{
	float Pout,Iout,Dout = 0;
	float differential = 0;
	
	Position_pid -> error = Position_pid -> target - Position_pid -> measure;
	Position_pid -> integral += Position_pid -> error;
	differential = Position_pid ->error - Position_pid -> last_error;
	
	if(Position_pid -> integral > PID_INTEGRAL_MAX)
		Position_pid -> integral = PID_INTEGRAL_MAX;
	if(Position_pid -> integral < -PID_INTEGRAL_MAX)
		Position_pid -> integral = -PID_INTEGRAL_MAX;//积分限幅
	
	Pout = Param_PID -> Kp * Position_pid -> error;
	Iout = Param_PID -> Ki * Position_pid -> integral;
	Dout = Param_PID -> Kd * differential;
	
	Position_pid -> output = Pout + Iout + Dout;
	
	Position_pid -> last_error = Position_pid ->error;
	
	return Position_pid -> output;
}

/*增量式*/
float Incremental_PID(InitTypeDef_Incremental_PID *Incremental_PID,InitTypeDef_Param_PID *Param_PID)
{
	float Pout,Iout,Dout = 0;
	float integral,differential = 0;
	
	Incremental_PID -> error = Incremental_PID -> target - Incremental_PID -> measure;
	integral = Incremental_PID -> error;
	differential = Incremental_PID -> error - 2 * Incremental_PID -> last_error + Incremental_PID -> last2_error;
	
	Pout = Param_PID -> Kp * (Incremental_PID -> error - Incremental_PID -> last_error);
	Iout = Param_PID -> Ki * integral;
	Dout = Param_PID -> Kd * differential;
	
	Incremental_PID -> output += Pout + Iout + Dout;
	
	Incremental_PID -> last_error = Incremental_PID -> error;
	
	return Incremental_PID -> output;
}

void Clear_PID(uint8_t mode)
{
	//清除陀螺仪PID参数
	if(mode == 1){
		Gyro_Correct_Position_PID.error = 0;
		Gyro_Correct_Position_PID.integral = 0;
		Gyro_Correct_Position_PID.last_error = 0;
		Gyro_Correct_Position_PID.measure = 0;
		Gyro_Correct_Position_PID.output = 0;
		Gyro_Correct_Position_PID.target = 0;
	}
	//清除校正PID参数
	else if(mode == 2){
		X_Correct_Position_PID.error = 0;
		X_Correct_Position_PID.integral = 0;
		X_Correct_Position_PID.last_error = 0;
		X_Correct_Position_PID.measure = 0;
		X_Correct_Position_PID.output = 0;
		X_Correct_Position_PID.target = 0;
	}
}
