#ifndef _START_TASK_H
#define _START_TASK_H
#include "FreeRTOS.h"
#include "task.h"
#include "step_motor_task.h"
#include "qr_code_task.h"
#include "gyro_task.h"
#include "camera_task.h"
#include "elec_switch_task.h"
#include "buzze.h"
#include "RQ_code.h"
#include "lcd_task.h"
#include "delay.h"


#define START_TASK_STACK_SIZE 128 /*开始任务*/
#define START_TASK_PRIO  1        //注意任务优先级和中断优先级的区别：任务优先级的数值越大，代表优先级越高；
extern TaskHandle_t Start_Task_Handler;  //中断优先级的数值越大，代表优先级越低。

#define STEP_MOTOR_TASK_STACK_SIZE 128  /*步进电机开启任务*/
#define STEP_MOTOR_TASK_PRIO  1 
extern TaskHandle_t Step_motor_Task_Handler;

#define LCD_TASK_STACK_SIZE 256   /*屏幕任务*/
#define LCD_TASK_PRIO  1 
extern TaskHandle_t Lcd_Task_Handler;

#define QR_CODE_TASK_STACK_SIZE 128   /*二维码扫描任务*/
#define QR_CODE_TASK_PRIO  1 
extern TaskHandle_t QR_code_Task_Handler;

#define GYRO_TASK_STACK_SIZE 128   /*陀螺仪校正任务*/
#define GYRO_TASK_PRIO  1 
extern TaskHandle_t Gyro_Task_Handler;

#define CAMERA_TASK_STACK_SIZE 128   /*摄像头寻中线任务*/
#define CAMERA_TASK_PRIO  1 
extern TaskHandle_t Camera_Task_Handler;

#define GRAB_PUT_TASK_STACK_SIZE 128  /*抓取和放置任务*/
#define GRAB_PUT_TASK_PRIO  1 
extern TaskHandle_t Grab_put_Task_Handler;

//#define ELEC_SWITCH_TASK_STACK_SIZE 128  /*光电开关定位任务*/
//#define ELEC_SWITCH_TASK_PRIO  1 
//extern TaskHandle_t Elec_Switch_Task_Handler;

void My_FreeRTOS_Init(void);
void Start_Task(void *pvParameters);
void Creat_Grab_Put_Task(void);
//void Creat_Elec_Switch_Task(void);

#endif

