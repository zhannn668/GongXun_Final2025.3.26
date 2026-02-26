#ifndef _QR_CODE_H
#define _QR_CODE_H
#include "usart.h"
#include "usart_motor_rec_new.h"
#include "motor_control_new.h"
#include "FreeRTOS.h"
#include "task.h"

void UART_8_DMA_Init(void);

extern uint8_t Grab_Order[6];
extern uint8_t Position_Circle;
extern uint8_t add_speed_flag;
#endif
