#include "steer_pwm_control.h"

void PWM_Start_Init(void)
{
	/*开启PWM波，并设置舵机初始角度*/
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);//PA8
	TIM1->CCR1 = 2450;  //500最小0度 1800对应180度 2450最大270度--蓝色的30kg舵机(转盘舵机)
	vTaskDelay(1000);
	                     //2450初始化   2270面向仓库   1350面向任务区
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_3);//PC8
	TIM3->CCR3 = 500;   //500最小0度  2500对应最大180度 -- 黑色舵机	(储存仓舵机)//500
	vTaskDelay(1000);
	                    //1--600  2--1440  3--2220
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_4);//PC9
	TIM3->CCR4 = 1590;  //500最小0度 1870对应180度 2500最大270度--红色舵机(夹爪舵机)//1590
	                    //1590抓取   1400松开
}

void Steer_PWM_Control(uint8_t Steer_Number,uint16_t CRRx_Value)
{
	/*Clamp_Steer--夹爪舵机*/
	if(Steer_Number == Clamp_Steer)
		TIM3 -> CCR4 = CRRx_Value;
	/*Turntable_Steer--转盘舵机*/
	if(Steer_Number == Turntable_Steer)
		TIM1 -> CCR1 = CRRx_Value;
	/*Store_Steer--储存仓舵机*/
	if(Steer_Number == Store_Steer)
		TIM3 -> CCR3 = CRRx_Value;
}
