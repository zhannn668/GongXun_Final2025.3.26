#ifndef USART_COM_NEW_H_
#define USART_COM_NEW_H_
#include "stm32f7xx_hal.h"
#include "usart_motor_rec_new.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#define OneCir_Pul 3200 //16细分下，电机转一圈的脉冲 25com
#define OneCir_Dis 128 //理论上走1cm的脉冲
struct Stepping_Motor_Param_New
{
	uint8_t  Motor_Address_New;     /*步进电机地址:可设置的地址为 1-247，地址 0 作为广播地址，上位机以 0
                                    地址下发命令后，所有连接到上位机的闭环电机都会执行这条命令*/
	uint8_t  Motor_Direction_New;      /*步进电机旋转方向:可设置数据为 0或1*/	
	uint16_t  Motor_Acceleration_New;   /*电机加速度（单位：转/分钟/秒）*/
	uint16_t Motor_Speed_New;         /*电机速度（单位：转/分钟）*/ 
	uint32_t Motor_Position_New;       /*电机位置*/
	uint32_t Motor_Rel_Abs_Position_New;  /*相对角度（00），绝对角度（01），相对角度是在现有位置加上
	                                      设置的电机位置，绝对角度是现有角度直接到达设置的电机角度*/
	uint8_t All_Motor_Connect_New;       /*多机同步标志*/      
	uint8_t  Check_Byte_New;           /*校验字节:默认为 0x6B*/
};
#endif

extern struct Stepping_Motor_Param_New Stepping_Motor_New;

void Motor_Speed_Control_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
void Motor_Pulse_Control_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
void Motor_Speed_Pulse_Control_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
void Motor_Stop(void);
void Motor_Position_Set_0_New(uint8_t IF_0x05);
void All_Motor_Syn(void);
float Read_Motor_Real_Position_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
uint16_t Read_Motor_Real_Speed_New(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
void Motor_Speed_Pulse_Control_U5(struct Stepping_Motor_Param_New* Stepping_Motor_Wheel);
