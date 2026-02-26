#ifndef _MOTOR_CONTROL_H
#define _MOTOR_CONTROL_H
#include "stm32f7xx_hal.h"
#include "command_function.h"
#include "pid.h"
#include "FreeRTOS.h"
#include "task.h"
#define Huart_Handler huart6
#define WHEEL_CIR 60*pi /*车轮周长*/
#define Go_Forward_Behind 0  /*小车前后行驶模式*/
#define Go_Left_Right 1      /*小车左右行驶模式*/
#define Transmit_Speed 0     /*仅发送速度*/
#define Transmit_Speed_Pulse 1 /*发送速度个脉冲*/
#define X_Correct 0            /*前后校正模式*/
#define Y_Correct 1            /*左右校正模式*/
#define MOTOR_UP  0            /*龙门吊上升*/
#define MOTOR_DOWN 1           /*龙门吊下降*/
#define Turn_Left  0           /*向左转，事实上只需要向左转*/
#define Turn_Right 1           /*向右转*/
#define Turn_Stop  2           /*停转，使用停转时应将速度和脉冲都置零*/
struct My_Motor_Param
{
	uint16_t Expect_Car_Speed_x;   /*期望小车的前后速度*/
	uint16_t Expect_Car_Speed_y;   /*期望小车的左右速度*/
	uint8_t  Expect_Go_Distance;   /*期望的行驶距离(需要换算成电机脉冲才能真正使用)*/
	float  Speed_Correct_Value;  /*速度校正值*/
	uint8_t  Car_Direction;        /*行驶方向：前进、右移赋值为1，向后、左移赋值为0*/
};

extern struct My_Motor_Param my_motor_param_val;
extern float X_Measure_Value;
extern float Y_Measure_Value;

void Motor_Go(struct My_Motor_Param *Car_Param,uint8_t Dir,uint8_t Mode);
void Motor_Correct(struct My_Motor_Param *Car_Param,uint8_t Correct_Mode);
void Motor_Turn(uint8_t Turn_Mode,uint8_t Com_Mode,uint16_t Turn_Speed,uint32_t Turn_Pulse);
#endif
