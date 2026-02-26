#ifndef GYRO_TASK_H
#define GYRO_TASK_H
#include "stm32f7xx_hal.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#define SIZE_1 25
#define QUEUE_GYRO_LENGTH 8
struct Gyro_Attitude
{
	float roll;       /* 横滚角，单位：° */
    float pitch;      /* 俯仰角，单位：° */
    float yaw;        /* 航向角，单位：° */
	
	float yaw_set; 	//软校准后的左右
	float compensateZ;
};

extern struct Gyro_Attitude attitude;
void Gyro_Task(void *pvParameters);
void Gyro_Receive_Init(void);
float Get_Based_Yaw(void);
void gyro_set_0(void);
void mpuZreset(float sensorangle ,float referangle);
QueueHandle_t GetQueueIR(void);
#endif
