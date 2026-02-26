#include "usart_motor_rec_new.h"
uint8_t motor_rx_buf_new[BUFFER_SIZE_NEW] = {0};//用于串口6的数据接收
uint8_t Command_Receive_New[8] = {0}; //同样用于串口6，得到接收的数据后进一步交给其他函数处理
uint8_t Receive_Byte = 0;//接收模式的对应字节--参照电机驱动说明书
uint8_t real_rx_len_new = 0;//串口6接收的数据剩余长度
uint8_t FLAG_NEW = 0;//用于串口6的标志位

/*仿照串口6定义串口5的变量，功能基本一致，用于龙门吊电机的数据接收*/
uint8_t motor_rx_buf_u5[BUFFER_SIZE_U5] = {0};
uint8_t real_rx_len_u5 = 0;
uint8_t FLAG_U5 = 0;
/*************************************************/
void DMA_Receive_Init_NEW(void)
{
	__HAL_UART_ENABLE_IT(&huart_handle,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart_handle,motor_rx_buf_new,BUFFER_SIZE_NEW);
	
	__HAL_UART_ENABLE_IT(&huart4,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart4,motor_rx_buf_u5,BUFFER_SIZE_U5);
}

/*串口6中断，用于四个轮子电机的数据接收*/
void USART6_IRQHandler(void)
{
	uint8_t temp_dma_count = 0;
	
	if(__HAL_UART_GET_FLAG(&huart_handle,UART_FLAG_IDLE)!=RESET)
	{
		__HAL_UART_CLEAR_IDLEFLAG(&huart_handle);
		HAL_UART_DMAStop(&huart_handle);
		
		temp_dma_count = __HAL_DMA_GET_COUNTER(&hdma_usart6_rx);
		real_rx_len_new = BUFFER_SIZE_NEW - temp_dma_count;
		
		if(real_rx_len_new > 0)/*忽视长度为0的返回值，为了解决一开始就进中断的问题*/
		{
			/*0x36返回的就是角度值*/
			if(motor_rx_buf_new[0] == Stepping_Motor_New.Motor_Address_New &&(motor_rx_buf_new[1] == 0x36) 
				&& motor_rx_buf_new[7] == 0x6B)
			{
				for(uint8_t j = 0; j < 12; j++)
					Command_Receive_New[j] = motor_rx_buf_new[j];
				Receive_Byte = 0;
			}
			/*0x35返回的就是速度值*/
			if(motor_rx_buf_new[0] == Stepping_Motor_New.Motor_Address_New &&(motor_rx_buf_new[1] == 0x35) 
				&& motor_rx_buf_new[5] == 0x6B)
			{
				for(uint8_t j = 0; j < 12; j++)
					Command_Receive_New[j] = motor_rx_buf_new[j];
				Receive_Byte = 0;
			}
		}
		if((motor_rx_buf_new[0] == Stepping_Motor_New.Motor_Address_New)&&(motor_rx_buf_new[1] == Receive_Byte)
			&&(motor_rx_buf_new[2] == 0x02)&&(motor_rx_buf_new[3] == 0x6B)){
			FLAG_NEW = 1;     //收到确认信息后，将确认标志位置1
		}
	}
	for(uint8_t i = 0; i < real_rx_len_new; i++)  /*在motor_rx_buf中将收到的数据清零*//*注意临时变量i要赋初始值*/
		motor_rx_buf_new[i] = 0;
	
	real_rx_len_new = 0;
	HAL_UART_Receive_DMA(&huart_handle,motor_rx_buf_new,BUFFER_SIZE_NEW);
	HAL_UART_IRQHandler(&huart_handle);
}

/*串口5中断，用于龙门吊电机的数据接收*/
void UART4_IRQHandler(void)
{
	uint8_t temp_dma_count_u5 = 0;
	
	if(__HAL_UART_GET_FLAG(&huart4,UART_FLAG_IDLE)!=RESET)
	{
		__HAL_UART_CLEAR_IDLEFLAG(&huart4);
		HAL_UART_DMAStop(&huart4);
		
		temp_dma_count_u5 = __HAL_DMA_GET_COUNTER(&hdma_uart4_rx);
		real_rx_len_u5 = BUFFER_SIZE_U5 - temp_dma_count_u5;
		
		if(real_rx_len_u5 > 0)/*忽视长度为0的返回值，为了解决一开始就进中断的问题*/
		{
			if(motor_rx_buf_u5[0] == 0x05 &&motor_rx_buf_u5[1] == 0x36&& motor_rx_buf_u5[7] == 0x6B)
			{
				for(uint8_t j = 0; j < 12; j++)
					Command_Receive_New[j] = motor_rx_buf_u5[j];
				Receive_Byte = 0;
			}
		}
		if((motor_rx_buf_u5[0] == 0x05)&&(motor_rx_buf_u5[1] == Receive_Byte)
			&&(motor_rx_buf_u5[2] == 0x02)&&(motor_rx_buf_u5[3] == 0x6B)){
			FLAG_U5 = 1;     //收到确认信息后，将确认标志位置1
		}
	}
	for(uint8_t i = 0; i < real_rx_len_u5; i++)  /*在motor_rx_buf中将收到的数据清零*//*注意临时变量i要赋初始值*/
		motor_rx_buf_u5[i] = 0;
	
	real_rx_len_u5 = 0;
	HAL_UART_Receive_DMA(&huart4,motor_rx_buf_u5,BUFFER_SIZE_U5);
	HAL_UART_IRQHandler(&huart4);
}

