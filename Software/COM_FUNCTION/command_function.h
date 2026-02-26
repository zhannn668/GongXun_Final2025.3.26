#ifndef _COM_FUNCTION_H
#define _COM_FUNCTION_H
#include "stm32f7xx_hal.h"
#include <stdlib.h>
#include "FreeRTOS.h"
#include "task.h"

extern uint8_t Receive_Mode;/*接收模式*/

#define  Get_Motor_Enable_Or_No_Receive_Mode   3  /*读取步进电机使能状态*/
#define  Get_Motor_Locked_Rotor_Receive_Mode   3  /*读取步进电机堵转状态*/
#define  Get_Motor_Atuo_Back_Zero_Receive_Mode 3  /*读取单圈上电自动回零状态标志*/
#define  Get_Encoder_Receive_Mode 4               /*读取编码器值*/
#define  Get_Error_Receive_Mode   4				  /*读取位置误差*/
#define  Get_Angle_Receive_Mode   6               /*读取电机角度累计值*/
#define  Get_Pulse_Receive_Mode   6               /*读取输入脉冲数*/


struct Stepping_Motor_Param
{
	uint8_t  Motor_Address;        /*步进电机地址:可设置的地址为 1-247，地址 0 作为广播地址，上位机以 0
                                    地址下发命令后，所有连接到上位机的闭环电机都会执行这条命令*/
	
	uint8_t  Motor_Direction;      /*步进电机旋转方向:可设置数据为 0或1*/
	
	uint16_t Motor_Speed;          /*步进电机的速度:可设置的速度档位为 0-1279*/
	uint8_t  Motor_Acceleration;   /*步进电机加速度:可设置的加速度档位为 0-255*/
	
	uint8_t  Check_Byte;           /*校验字节:默认为 0x6B*/
	uint8_t  Sub_Divide_Step;      /*细分步数:可设置的细分步数范围 1-256，注意：0对应256细分，FF对应255细分*/
	uint8_t  Able_EN_Or_No;        /*步进电机使能状态: 0x00对应不使能；0x01对应使能*/
	uint32_t Pulse_Number;         /*脉冲数:可设置的脉冲数 0-16,777,215*/
};

extern struct Stepping_Motor_Param Stepping_Motor;
extern uint8_t Command_Receive[10];
//extern uint8_t Command_Receive_1[6];
void Control_Stepping_Motor_Speed_Pulse(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
void Control_Stepping_Motor_Speed(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
int32_t Read_Stepping_Motor_Angle(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
int16_t Read_Stepping_Motor_Angle_Error(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
uint16_t Read_Stepping_Motor_Ecoder(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
int32_t Read_Stepping_Motor_Pulse(struct Stepping_Motor_Param* Stepping_Motor_Wheel,UART_HandleTypeDef *Usart_Handle);
int32_t Get_Average_Position_Value(void);
void Motor_Actived_Function(void);
void Motor_Position_Set_Zero(void);
#endif
