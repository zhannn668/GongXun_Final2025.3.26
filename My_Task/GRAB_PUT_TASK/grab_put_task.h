#ifndef _GRAB_PUT_TASK_H
#define _GRAB_PUT_TASK_H
#include "stm32f7xx_hal.h"
#include "steer_pwm_control.h"
#include "usart_com_new.h"
#include "usart_motor_rec_new.h"
#include "start_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "jetson_nano.h"



#define red  1
#define blue 3
#define green 2

#define need_correct 1
#define inneed_correct 0

#define new_down_up_recieve 360*4.55

extern uint8_t Position_Circle;
extern uint8_t order_position;
extern uint8_t x_sucess_flag;
extern uint8_t y_sucess_flag;
void goto_the_order(uint8_t position_temp, uint8_t order_position_temp,uint8_t correct_flag);
void goto_nest_order(uint8_t position_temp, uint8_t order_position_temp,uint8_t correct_flag);
uint8_t Grab_Task(uint8_t the_first);
void Put_Task(void);
void Car_Locate(float line,uint8_t select_speed,uint16_t time_out);
void goodom(uint8_t num);
void action(uint8_t num);
void catch_(uint8_t num);
//2023-09-19
uint8_t catch_object_from_store(uint8_t num);

uint8_t take_object_from(void);
uint8_t catch_the_object(uint8_t mode);

uint8_t put_out_object(uint8_t mode);

void Find_mode_Com(uint8_t mode);

extern int map[6][3]; 

void positioning(uint8_t num);

#endif
