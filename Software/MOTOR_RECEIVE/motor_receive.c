#include "motor_receive.h"
#include "usart.h"
#include "command_function.h"
#include "string.h"
#include "motor_control.h"
uint8_t motor_rx_buf[BUFFER_SIZE] = {0};
uint8_t real_rx_len = 0;
uint8_t FLAG = 0;
void DMA_Receive_Init(void)
{
	__HAL_UART_ENABLE_IT(&Huart_Handler,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&Huart_Handler,motor_rx_buf,BUFFER_SIZE);
}

//void USART6_IRQHandler(void)
//{
//	uint8_t temp_dma_count = 0;
//	
//	if(__HAL_UART_GET_FLAG(&Huart_Handler,UART_FLAG_IDLE)!=RESET)
//	{
//		__HAL_UART_CLEAR_IDLEFLAG(&Huart_Handler);
//		HAL_UART_DMAStop(&Huart_Handler);
//		
//		temp_dma_count = __HAL_DMA_GET_COUNTER(&hdma_usart6_rx);
//		real_rx_len = BUFFER_SIZE - temp_dma_count;
//		
//		if(real_rx_len > 0)/*忽视长度为0的返回值，为了解决一开始就进中断的问题*/
//		{
//			if((Receive_Mode == Get_Encoder_Receive_Mode)||(Receive_Mode == Get_Error_Receive_Mode)||
//			(Receive_Mode == Get_Angle_Receive_Mode)||(Receive_Mode == Get_Pulse_Receive_Mode))
//			{
//				if(motor_rx_buf[0] == Stepping_Motor.Motor_Address && motor_rx_buf[Receive_Mode - 1] == 0x6B)
//				{
//					for(uint8_t j = 0; j < Receive_Mode; j++)
//						Command_Receive[j] = motor_rx_buf[j];
//					Receive_Mode = 0;//模式清零
//				}
//			}
//			if((motor_rx_buf[1] == 0x02)&&(motor_rx_buf[2] == 0x6B)){//接收“确认收到，即地址+0x02+0x6B”
//					FLAG = 1;     //收到确认信息后，将确认标志位置1
//			}
////			if((motor_rx_buf[0] == 0x01)&&(Stepping_Motor.Motor_Address == 0x00)&&(motor_rx_buf[1] == 0x02)
////				&&(motor_rx_buf[2] == 0x6B))
////				FLAG = 1;         //用于广播的接收情况，因为广播的地址为0x00,但是只有地址为0x01的电机会返回
//		}						  //确认信号
//	}
//	
//	//memset(motor_rx_buf,0,real_rx_len);
//	for(uint8_t i = 0; i < real_rx_len; i++)  /*在motor_rx_buf中将收到的数据清零*//*注意临时变量i要赋初始值*/
//		motor_rx_buf[i] = 0;
//	
//	real_rx_len = 0;
//	HAL_UART_Receive_DMA(&Huart_Handler,motor_rx_buf,BUFFER_SIZE);
//	HAL_UART_IRQHandler(&Huart_Handler);
//}
