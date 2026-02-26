#include "lcd_task.h"
#include "step_motor_task.h"

SemaphoreHandle_t g_lcdTicks; 

extern uint8_t Grab_Order[6];



void LCD_Task(void *pvParameters)
{
	
	LCD_Init();	//初始化
	g_lcdTicks = xSemaphoreCreateBinary();
	LCD_Fill(0,0,160,128,GRED);
	
	/* 获得信号量 */
	xSemaphoreTake(g_lcdTicks, portMAX_DELAY);
	
	LCD_ShowIntNum(0,10,Grab_Order[0],3,BLACK,WHITE,32);
	LCD_ShowIntNum(50,10,Grab_Order[1],3,BLACK,WHITE,32);
	LCD_ShowIntNum(100,10,Grab_Order[2],3,BLACK,WHITE,32);
	LCD_ShowString(80,45,"+",BLACK,WHITE,32,0);
	vTaskDelay(200);
	LCD_ShowIntNum(0,80,Grab_Order[3],3,BLACK,WHITE,32);
	LCD_ShowIntNum(50,80,Grab_Order[4],3,BLACK,WHITE,32);
	LCD_ShowIntNum(100,80,Grab_Order[5],3,BLACK,WHITE,32);
	///////////////调试阶段打印速度
	//vTaskDelay(500);
	 // 清屏
//    LCD_Fill(0, 0, 160, 128, BLACK);
////	
//	while(1){
//		//char speedStr[16]; // 假设速度字符串不会超过15个字符
//        //snprintf(speedStr, sizeof(speedStr), "S: %d", speed_now); // 格式化速度字符串
//        
////        // 计算字符串长度，以便居中显示
////        int strLength = LCD_GetStringWidth(speedStr, 32); // 假设使用32号字体
////        int x = (160 - strLength) / 2; // 计算x坐标，使字符串居中
//        
//        // 在LCD的正中央打印速度
//        LCD_ShowIntNum(0,80,speed_now,3,BLACK,WHITE,32);
//        
//        vTaskDelay(50); // 根据需要调整延时
//	}
	vTaskDelete(NULL);
	
	
}



