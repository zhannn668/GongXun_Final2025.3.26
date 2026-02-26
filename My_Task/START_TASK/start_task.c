#include "start_task.h"



TaskHandle_t Start_Task_Handler;
TaskHandle_t Step_motor_Task_Handler;
TaskHandle_t QR_code_Task_Handler;
TaskHandle_t Gyro_Task_Handler;
TaskHandle_t Camera_Task_Handler;
TaskHandle_t Grab_put_Task_Handler;
TaskHandle_t Elec_Switch_Task_Handler;
TaskHandle_t Lcd_Task_Handler;


/*函数功能：创建开始任务*/
void My_FreeRTOS_Init(void)
{
    xTaskCreate((TaskFunction_t        )   Start_Task,
			  (char *                )   "Start_Task",
			  (configSTACK_DEPTH_TYPE)   START_TASK_STACK_SIZE,
			  (void *                )   NULL,
			  (UBaseType_t           )   START_TASK_PRIO,
			  (TaskHandle_t *        )   &Start_Task_Handler );
	
	vTaskStartScheduler();
}

/*开始任务创建“步进电机开启任务”、“二维码扫描任务”、
“陀螺仪校正任务”、“摄像头寻中线任务”......*/
void Start_Task(void *pvParameters)
{
	delay_init();			//delay_ms和delay_us初始化
	DMA_Receive_Init_NEW();
	Gyro_Receive_Init();
	PID_Init();
	PWM_Start_Init();
	DMA_Data_From_Jetson();
	UART_8_DMA_Init();
	
	
	xTaskCreate((TaskFunction_t        )   Step_Motor_Task,
			    (char *                )   "Step_Motor_Task",
			    (configSTACK_DEPTH_TYPE)   STEP_MOTOR_TASK_STACK_SIZE,
			    (void *                )   NULL,
			    (UBaseType_t           )   STEP_MOTOR_TASK_PRIO,
			    (TaskHandle_t *        )   &Step_motor_Task_Handler );

	xTaskCreate((TaskFunction_t        )   LCD_Task,
			    (char *                )   "LCD_Task",
			    (configSTACK_DEPTH_TYPE)   LCD_TASK_STACK_SIZE,
			    (void *                )   NULL,
			    (UBaseType_t           )   LCD_TASK_PRIO,
			    (TaskHandle_t *        )   &Lcd_Task_Handler );			
				
//	xTaskCreate((TaskFunction_t        )   QR_Code_Task,
//			    (char *                )   "QR_Code_Task",
//			    (configSTACK_DEPTH_TYPE)   QR_CODE_TASK_STACK_SIZE,
//			    (void *                )   NULL,
//			    (UBaseType_t           )   QR_CODE_TASK_PRIO,
//			    (TaskHandle_t *        )   &QR_code_Task_Handler );

//	xTaskCreate((TaskFunction_t        )   Gyro_Task,
//			    (char *                )   "Gyro_Task",
//			    (configSTACK_DEPTH_TYPE)   GYRO_TASK_STACK_SIZE,
//			    (void *                )   NULL,
//			    (UBaseType_t           )   GYRO_TASK_PRIO,
//			    (TaskHandle_t *        )   &Gyro_Task_Handler );
				
//	xTaskCreate((TaskFunction_t        )   Camera_Task,
//			    (char *                )   "Camera_Task",
//			    (configSTACK_DEPTH_TYPE)   CAMERA_TASK_STACK_SIZE,
//			    (void *                )   NULL,
//			    (UBaseType_t           )   CAMERA_TASK_PRIO,
//			    (TaskHandle_t *        )   &Camera_Task_Handler );
	
	HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_4);
	vTaskDelete(Start_Task_Handler);
}

//void Creat_Grab_Put_Task(void)/*创建抓取和放置任务*/
//{
//	xTaskCreate((TaskFunction_t      )   Grab_Put_Task,
//			  (char *                )   "Grab_Put_Task",
//			  (configSTACK_DEPTH_TYPE)   GRAB_PUT_TASK_STACK_SIZE,
//			  (void *                )   NULL,
//			  (UBaseType_t           )   GRAB_PUT_TASK_PRIO,
//			  (TaskHandle_t *        )   &Grab_put_Task_Handler );
//	
//	vTaskStartScheduler();
//}

