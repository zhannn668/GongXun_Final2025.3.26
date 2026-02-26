#ifndef MOTOR_CONTROL_NEW_H
#define MOTOR_CONTROL_NEW_H
#include "stm32f7xx_hal.h"
#include "usart_motor_rec_new.h"
#include "usart_com_new.h"
#include "pid.h"
#include "step_motor_task.h"
#include "queue.h"
#define Huart_Handler huart6
#define WHEEL_CIR 60*pi /*车轮周长*/
#define Forward 0  /*小车前行驶模式*/
#define Go_Left_Right 1      /*小车左右行驶模式*/
#define Behind 2  /*小车后行驶模式*/
#define Left_Behind 3  /*小车向左后方行驶*/
#define Left_Forward  4  /*左前方行驶方向*/

#define Transmit_Speed 0     /*仅发送速度*/
#define Transmit_Speed_Pulse 1 /*发送速度个脉冲*/
#define X_Correct 0            /*前后校正模式*/
#define Y_Correct 1            /*左右校正模式*/
#define MOTOR_UP  0            /*龙门吊上升*/
#define MOTOR_DOWN 1           /*龙门吊下降*/
#define Turn_Left  0           /*向左转，事实上只需要向左转*/
#define Turn_Right 1           /*向右转*/
#define Turn_Stop  2           /*停转，使用停转时应将速度和脉冲都置零*/
struct My_Motor_Param_New
{
	uint16_t Car_Speed_x;     /*期望小车的前后速度*/
	uint16_t Car_Speed_y;     /*期望小车的左右速度*/
	uint8_t  Go_Distance_New;     /*期望的行驶距离*/
	float  Speed_Correct_Value_New;  /*速度校正值*/
	uint8_t  Car_Direction_New;     /*行驶方向：前进、右移赋值为1，向后、左移赋值为0*/
};

extern struct My_Motor_Param_New my_motor_param_val_new;
extern float dis_to_aim ;


void Motor_Go_New(struct My_Motor_Param_New *Car_Param,uint8_t Dir,uint8_t Com_Mode,uint8_t Num_Mode);
void Motor_Turn_New(uint8_t Turn_Mode,uint8_t Com_Mode,uint16_t Turn_Speed,uint32_t Turn_Angle);
void Motor_Correct(uint8_t Correct_Mode);
float Get_Position_From_Error(float Position_Error,uint8_t Correct_Mode);
float Get_Correct_Speed(float Angle_Target);
void Motor_Up_Down(uint8_t Dir,uint16_t Speed,uint32_t Motor_Pulse);

void Car_Correct(float x,float y,uint8_t select_speed);
float Get_Speed_From_Error(float dis_error);

#endif
