#ifndef _MOTOR_RECEIVE_H
#define _MOTOR_RECEIVE_H
#include "stm32f7xx_hal.h"

#define BUFFER_SIZE 10
extern uint8_t FLAG;
void DMA_Receive_Init(void);
#endif
