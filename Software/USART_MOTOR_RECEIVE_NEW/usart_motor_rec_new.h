#ifndef _USART_MOTOR_REC_NEW_H_
#define _USART_MOTOR_REC_NEW_H_
#include "stm32f7xx_hal.h"
#include "usart.h"
#include "usart_com_new.h"
#define huart_handle huart6
#define BUFFER_SIZE_NEW 10
#define BUFFER_SIZE_U5  10
extern uint8_t FLAG_NEW;
extern uint8_t Receive_Byte;
extern uint8_t Command_Receive_New[8];
void DMA_Receive_Init_NEW(void);
#endif
