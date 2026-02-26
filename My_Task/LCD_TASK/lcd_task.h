#ifndef _LCD_TASK_H
#define _LCD_TASK_H
#include "start_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "semphr.h" 


#include "lcd.h"
#include "RQ_code.h"
#include "lcd_init.h"


#define sizeofword   38
void LCD_Task(void *pvParameters);



#endif
