#include "qr_code_task.h"
#include "gyro_task.h"
#include "tim.h"
#include "math.h"
//uint8_t QR_Buf[6] = {0};
//uint8_t temp_qr[15] = {0};
//void QR_Code_Task(void *pvParameters)
//{
//	HAL_UART_Receive_DMA(&huart8,QR_Buf,15);
//}

//void UART8_IRQHandler(void)
//{
//	uint8_t flag = 0;
//	if(UART8->ISR&(0X01<<4)){
//		HAL_UART_DMAStop(&huart8);
//		if(temp_qr[0]==0x48&&temp_qr[1]==0x45&&temp_qr[2]==0x41&&temp_qr[3]==0x44
//			&&temp_qr[11]==0x54&&temp_qr[12]==0x41&&temp_qr[13]==0x49&&temp_qr[14]==0x4C){
//			flag = 1;
//		}
//		if(flag){
//			HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_9);
//			for(uint8_t i = 0,j = 4;i < 3;i++,j++)
//				QR_Buf[i] = temp_qr[j];
//			for(uint8_t i = 3,j = 8;i < 6;i++,j++)
//				QR_Buf[i] = temp_qr[j];
//		}
//		for(uint8_t i = 0;i < 50;i++)
//			temp_qr[i] = 0;
//	    flag = 0;
//		UART8->ICR = UART8->ICR | (0X01<<4);
//		HAL_UART_Receive_DMA(&huart8,temp_qr,sizeof(temp_qr));
//	}
//}
#define acc 80
#define lspeed 40
#define left_d OneCir_Pul*0.07
uint8_t aa[3] = {1,2,3};
//void QR_Code_Task(void *pvParameters)
//{
//	
//	vTaskDelay(1500);
//	beer_on();
//	while(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_12)==SET)
//	{
//		vTaskDelay(5);
//	}
//	while(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_12)==RESET)
//	{
//		vTaskDelay(2);
//	}
//	action(2);
//	
//	float p_orignal,i_orignal,d_orignal = 0;
//	p_orignal =  X_Correct_Param_PID.Kp ; 
//		 i_orignal =  X_Correct_Param_PID.Ki ; 
//		 d_orignal =  X_Correct_Param_PID.Kd ; 
//		
//		 X_Correct_Param_PID.Kp = 0.25f;
//		 X_Correct_Param_PID.Ki = 0.02f;
//		 X_Correct_Param_PID.Kd = 0.0f;
//		
//		 catch_(4);//松开
//		 Find_mode_Com(3);
//			
//		 the_center_x = x_y_center[1][0];
//		 the_center_y = x_y_center[1][1];
//			
//		 Position_Circle = red;
//		 positioning(2);
//		 beer_on();
//		 Find_mode_Com(4);
//		
///*-------------------调整完毕后前往目标区域，第一个目标------------------------------------*/			
//		 if(aa[0]!=red){
//		 /*左平移一小段*/
//			Stepping_Motor_New.Motor_Acceleration_New = acc;
//			my_motor_param_val_new.Car_Speed_x = 0;
//			my_motor_param_val_new.Car_Speed_y = lspeed;
//			my_motor_param_val_new.Car_Direction_New = Go_Left;
//			Stepping_Motor_New.Motor_Position_New = left_d;
//			Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
//			vTaskDelay(600);
//			goto_the_order(Position_Circle,aa[0]);
//		    vTaskDelay(1600);
//			catch_(4);//松开
//		
//			if(Position_Circle == red){
//				the_center_x = x_y_center[1][0];
//				the_center_y = x_y_center[1][1];
//			}
//			else if(Position_Circle == green)
//			{
//				the_center_x = x_y_center[2][0];
//				the_center_y = x_y_center[2][1];
//			}
//			else if(Position_Circle == blue)
//			{
//				the_center_x = x_y_center[3][0];
//				the_center_y = x_y_center[3][1];
//			}
//			Find_mode_Com(3);
//			vTaskDelay(100);
//			positioning(2);
//			beer_on();//完成定位
//		}
//		catch_object_from_store(1);
//		put_out_object(1);
//		vTaskDelay(100);//等待爪子升起一点
//		/*左平移一小段*/
//		Stepping_Motor_New.Motor_Acceleration_New = acc;
//		my_motor_param_val_new.Car_Speed_x = 0;
//		my_motor_param_val_new.Car_Speed_y = lspeed;
//		my_motor_param_val_new.Car_Direction_New = Go_Left;
//		Stepping_Motor_New.Motor_Position_New = left_d;
//		Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
//		vTaskDelay(600);
//		
///*---------------------第二个目标------------------------------------*/	
//		Find_mode_Com(4);
//		goto_the_order(Position_Circle,aa[1]);
//		vTaskDelay(2000);
//		catch_(4);//松开
//		if(Position_Circle == red){
//		    the_center_x = x_y_center[1][0];
//			the_center_y = x_y_center[1][1];
//		}
//		else if(Position_Circle == green)
//		{
//			the_center_x = x_y_center[2][0];
//			the_center_y = x_y_center[2][1];
//		}
//		else if(Position_Circle == blue)
//		{
//			the_center_x = x_y_center[3][0];
//			the_center_y = x_y_center[3][1];
//		}
//		Find_mode_Com(3);
//		vTaskDelay(100);
//		positioning(2);
//		beer_on();
//		catch_object_from_store(2);
//		put_out_object(1);
//		vTaskDelay(100);//等待爪子升起一点
//		Find_mode_Com(4);
//		/*左平移一小段*/
//		Stepping_Motor_New.Motor_Acceleration_New = acc;
//		my_motor_param_val_new.Car_Speed_x = 0;
//		my_motor_param_val_new.Car_Speed_y = lspeed;
//		my_motor_param_val_new.Car_Direction_New = Go_Left;
//		Stepping_Motor_New.Motor_Position_New = left_d;
//		Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
//		vTaskDelay(600);
//			
///*-------------------第三个目标-----------------------------*/
//		  
//		goto_the_order(Position_Circle,aa[2]);  
////		Motor_Up_Down(MOTOR_DOWN,200,360*1.5);
//		vTaskDelay(1600);
//		Find_mode_Com(3);
//		vTaskDelay(200);
//		catch_(4);//松开
//		if(Position_Circle == red){
//		the_center_x = x_y_center[1][0];
//		the_center_y = x_y_center[1][1];
//		}
//		else if(Position_Circle == green)
//		{
//		the_center_x = x_y_center[2][0];
//		the_center_y = x_y_center[2][1];
//		}
//		else if(Position_Circle == blue)
//		{
//		the_center_x = x_y_center[3][0];
//		the_center_y = x_y_center[3][1];
//		}
//			
//		positioning(2);
//		beer_on();
////		Motor_Up_Down(MOTOR_UP,200,360*1.5);
////	  vTaskDelay(1000);
//		catch_object_from_store(3);
//		put_out_object(1);
//		vTaskDelay(100);//等待爪子升起一点
//        /*左平移一小段*/			
//		Stepping_Motor_New.Motor_Acceleration_New = acc;
//		my_motor_param_val_new.Car_Speed_x = 0;
//		my_motor_param_val_new.Car_Speed_y = lspeed;
//		my_motor_param_val_new.Car_Direction_New = Go_Left;
//		Stepping_Motor_New.Motor_Position_New = OneCir_Pul*0.025f;
//		Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
//		vTaskDelay(600);
//		/*回收物料*/
//		Recieve_object();
//	while(1){
//		vTaskDelay(2);
//	}
//}
void QR_Code_Task(void *pvParameters)
{
	vTaskDelay(1500);
	beer_on();
	while(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_12)==SET)
	{
		vTaskDelay(5);
	}
	while(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_12)==RESET)
	{
		vTaskDelay(2);
	}
	Find_mode_Com(1);
	action(2);
//	Motor_Up_Down(MOTOR_DOWN,350,360*1.3);
//	vTaskDelay(1500);
//	catch_(2);
//	Motor_Up_Down(MOTOR_UP,350,360*1.3);
	
	while(1){
		vTaskDelay(2);
	}
}


