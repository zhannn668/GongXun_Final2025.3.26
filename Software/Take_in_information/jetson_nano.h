#ifndef _DATA_FROM_JETSON_H
#define _DATA_FROM_JETSON_H
#include "FreeRTOS.h"
#include "task.h"
#include "usart.h"
#include "motor_control_new.h"
#define DATA_JETSON_SIZE 10 //X轴和Y轴的误差-+250~-+350 事实上只需要用到12位，负数用到16位
extern uint8_t locate_time;
extern uint8_t true_color;
extern float x_y_center[8][2];
extern float the_center_x;
extern float the_center_y;
extern float X_Measure;
extern float Y_Measure;
extern uint8_t stop_flag;
extern int16_t line_error;
extern int angle;
extern int rec_success;
#define X_Correct 0            /*前后校正模式*/
#define Y_Correct 1  

void DMA_Data_From_Jetson(void);
void select_first_center(float *center_x,float *center_y,uint8_t Circle);
void select_second_center(float *center_x, float *center_y, uint8_t Circle);
void Line_correct(int error);
#endif
