#ifndef _STEER_PWM_CONTROL_H
#define _STEER_PWM_CONTROL_H
#include "stm32f7xx_hal.h"
#include "tim.h"
#include "FreeRTOS.h"
#include "task.h"

#define Clamp_Steer     0  /*夹爪上的舵机*/
#define Turntable_Steer 1  /*龙门吊转盘的舵机*/
#define Store_Steer     2  /*仓库转盘的舵机*/

void PWM_Start_Init(void);
void Steer_PWM_Control(uint8_t Steer_Number,uint16_t CRRx_Value);
#endif
