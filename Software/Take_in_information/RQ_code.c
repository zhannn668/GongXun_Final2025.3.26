#include "RQ_code.h"
#include "gyro_task.h"
#include "tim.h"
#include "math.h"
#include "jetson_nano.h"
#include "string.h"
#include "semphr.h" 
#define BUFFER_SIZE  11
uint8_t Position_Circle = 0;
  uint8_t Grab_Order[6] = {2,3,1,2,3,1};
//uint8_t Grab_Order[6] = {0};
uint8_t temp_qr[BUFFER_SIZE] = {0};
uint8_t add_speed_flag = 0;

extern SemaphoreHandle_t g_lcdTicks;
void UART_8_DMA_Init(void)
{
	__HAL_UART_ENABLE_IT(&huart8,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart8,temp_qr,7);
}
/*将二维码数据作为抓取物料的顺序*/
void UART8_IRQHandler(void)
{
	uint8_t real_rx_len_QR = 0;
	if(__HAL_UART_GET_FLAG(&huart8,UART_FLAG_IDLE)!=RESET){
		__HAL_UART_CLEAR_IDLEFLAG(&huart8);
		HAL_UART_DMAStop(&huart8);
		uint8_t temp_dma_QR = __HAL_DMA_GET_COUNTER(&hdma_uart8_rx);
		real_rx_len_QR= BUFFER_SIZE_NEW - temp_dma_QR;
		if(real_rx_len_QR > 0){
//			if(temp_qr[0] == 0x55){
//				HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_9);
//				Grab_Order[0] = temp_qr[1] - 0x30;
//				Grab_Order[1] = temp_qr[2] - 0x30;
//				Grab_Order[2] = temp_qr[3] - 0x30;
//				Grab_Order[3] = temp_qr[4] - 0x30;
//				Grab_Order[4] = temp_qr[5] - 0x30;
//				Grab_Order[5] = temp_qr[6] - 0x30;
//				add_speed_flag = 1;
//			}
			if(temp_qr[3] == 0x2B){   //二维码
				Grab_Order[0]=  temp_qr[0]-48;
				Grab_Order[1]=  temp_qr[1]-48;
				Grab_Order[2]=  temp_qr[2]-48;
				Grab_Order[3]=  temp_qr[4]-48;
				Grab_Order[4]=  temp_qr[5]-48;
				Grab_Order[5]=  temp_qr[6]-48;
				add_speed_flag = 1;
			/* 释放信号量 */
			BaseType_t xHigherPriorityTaskWoken = pdFALSE;
			xSemaphoreGiveFromISR(g_lcdTicks,&xHigherPriorityTaskWoken);
				
		    }
			
			memset(temp_qr,0,real_rx_len_QR);
			real_rx_len_QR = 0;
			HAL_UART_Receive_DMA(&huart8,temp_qr,sizeof(temp_qr));
			HAL_UART_IRQHandler(&huart8);
		}
	}
}
