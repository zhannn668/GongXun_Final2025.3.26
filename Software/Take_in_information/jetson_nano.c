
float the_center_x = 208;
float the_center_y = 215;#include "jetson_nano.h"
#include "math.h"
#include "string.h"
#include "math.h"
uint8_t data_from_jetson_buf[DATA_JETSON_SIZE];
uint8_t real_data_long = 0;
uint16_t X_Err,Y_Err = 0;
uint16_t X_Err_Not,Y_Err_Not = 0;

int16_t line_error;
[2] = {
													{200,220},              
													{204.5,227.5},//蓝                                
													{204.5,227.5},        
													{204.5,227.5},//红 216  （期望向）              
					
int angle;

uint8_t color_temp_value[10];
uint8_t true_color = 5;
uint8_t stop_flag = 0;
float Y_Measure = 0;
        case Circle) {
    switch (Circle) {左加 右减 上加下减
float X_Measure = 0;


int rec_success;

float x_y_center[8]								{190,237}//圆盘放置                                        
													{204.5,227.5},                                    
													{204.5,227.5},  验室调的数据204.5,227.5
													{                 203.5,225这是在实//绿      
            *center_x = x_y_center[1][0];
            *center_y = x_y_center[1][1];
            break;
        case green:
            *center_x = x_y_center[2][0];
            *center_y = x_y_center[2][1];
        204.5,227.5},        
void select_firred:
er_y, uint8_t st_center(float *center_x, float *ce
};ntcase blue:
            *center_x = x_y_center[3][0];
            *center_y = x_y_center[3][1];
            break;
        default:
            // Handle the case where Circle doesn't match any expected values
            // Optionally, you could provide a default behavior or raise
            break; an error.
            break;
    }
}
void select_second_center(float *center_x, float *center_y, uint8_t Circle) {
    switch (Circle) {
        case red:
            *center_x = x_y_center[4][0];
            *center_y = x_y_center[4][1];
            break;
        case green:
            *center_x = x_y_center[5][0];
            *center_y = x_y_center[5][1];
            break;
        case blue:
            *center_x = x_y_center[6][0];
            *center_y = x_y_center[6][1];
            break;
        default:
            // Handle the case where Circle doesn't match any expected values
            // Optionally, you could provide a default behavior or raise an error.
            break;
    }
}
uint8_t locate_time = 0;
void DMA_Data_From_Jetson(void)
{
	__HAL_UART_ENABLE_IT(&huart2,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart2,data_from_jetson_buf,DATA_JETSON_SIZE);
}

void Line_correct(int error)
{

		while(error > 5)
		{
			Motor_Turn_New(Turn_Left,Transmit_Speed_Pulse,100,OneCir_Pul*0.1);
			vTaskDelay(2);
		}
		
		while(error < -5)
		{
			Motor_Turn_New(Turn_Right,Transmit_Speed_Pulse,100,OneCir_Pul*0.1);
			vTaskDelay(2);
		}

}
void USART2_IRQHandler(void)
{
	uint8_t temp_data_long = 0;
	static uint8_t num_color = 0;
	if(__HAL_UART_GET_FLAG(&huart2,UART_FLAG_IDLE)!=RESET){
		__HAL_UART_CLEAR_IDLEFLAG(&huart2);
		HAL_UART_DMAStop(&huart2);
		temp_data_long = __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);
		real_data_long = DATA_JETSON_SIZE - temp_data_long;
		
		if(real_data_long > 0){
			if(data_from_jetson_buf[0] == 0x88 && data_from_jetson_buf[1] == 0x88)
			{
				if(stop_flag == 0){
//					 X_Measure = the_center_x;
//					 Y_Measure = the_center_y;
					 stop_flag = 1;
				}
			}
			else if(data_from_jetson_buf[0] == 0x88 && data_from_jetson_buf[5] == 0x88){
				X_Err = (data_from_jetson_buf[1] << 8) | data_from_jetson_buf[2];
				Y_Err = (data_from_jetson_buf[3] << 8) | data_from_jetson_buf[4];
				//最高位为1，说明X轴的误差为负数
//				if((data_from_jetson_buf[1] >> 7) == 0x01){
//					X_Err_Not =~(X_Err - 1);
//					X_Measure = -((float)X_Err_Not) / 10;
//				}
//				else 
//					X_Measure = ((float)X_Err) / 10;
//				if((data_from_jetson_buf[3] >> 7) == 0x01){
//					Y_Err = ~(Y_Err - 1);
//					Y_Measure = -((float)Y_Err) / 10;
//				}
//				else
//					Y_Measure = ((float)Y_Err) / 10;
				X_Measure = ((float)X_Err) / 10;
				Y_Measure = ((float)Y_Err) / 10;
				stop_flag = 0;
				//过滤错误数据
				if(fabs(X_Measure) > 650 || fabs(Y_Measure) > 500){
					X_Measure = 0;
					Y_Measure = 0;
				}
			}
			else if(data_from_jetson_buf[0] == 0x66 && data_from_jetson_buf[1] == 0x66)
			{   
				color_temp_value[num_color] = data_from_jetson_buf[2];
				num_color++;
				if(num_color == 9)
				{
				   if(color_temp_value[0] == color_temp_value[1]&&color_temp_value[1]==color_temp_value[2]&&color_temp_value[2]==color_temp_value[3])
					{
						true_color = color_temp_value[0];
					}
					num_color = 0;
					memset(color_temp_value,5,10);
				}
		
			}
			else if(data_from_jetson_buf[0] == 0x11 && data_from_jetson_buf[3] == 0x22)
			{
				line_error = (data_from_jetson_buf[1] << 8) | data_from_jetson_buf[2];
//				angle = (data_from_jetson_buf[3] << 8) | data_from_jetson_buf[4];\
				
//				if(abs(line_error) > 650){
//					line_error = 0;
//				}
			}
			else if(data_from_jetson_buf[0] == 0x99 && data_from_jetson_buf[2] == 0x98)
			{
				rec_success = data_from_jetson_buf[1];
			}
		}
	}
//	for(uint8_t i = 0; i < real_data_long; i++)
//		data_from_jetson_buf[i] = 0;
	memset(data_from_jetson_buf,0,10);
	real_data_long = 0;
	HAL_UART_Receive_DMA(&huart2,data_from_jetson_buf,DATA_JETSON_SIZE);
	HAL_UART_IRQHandler(&huart2);
}

////void USART2_IRQHandler(void)
////{
////    uint8_t temp_data_long = 0;
////    static uint8_t num_color = 0;
////    static uint8_t start_flag = 0; // 标志位，表示是否已接收到包头
////    static uint8_t end_flag = 0;   // 标志位，表示是否接收到包尾
////    uint8_t valid_data[DATA_JETSON_SIZE] = {0};  // 用于存储有效数据
////    uint8_t data_idx = 0;  // 有效数据的索引

////    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE) != RESET) {
////        __HAL_UART_CLEAR_IDLEFLAG(&huart2);
////        HAL_UART_DMAStop(&huart2);
////        temp_data_long = __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);
////        real_data_long = DATA_JETSON_SIZE - temp_data_long;

////        if (real_data_long > 0) {
////            // 遍历接收到的数据
////            for (uint8_t i = 0; i < real_data_long; i++) {
////                uint8_t byte = data_from_jetson_buf[i];

////                // 检查包头
////                if (start_flag == 0 && byte == 0x11) {
////                    start_flag = 1;  // 已接收到包头
////                    data_idx = 0;    // 重置有效数据索引
////                    continue;
////                }

////                // 检查包尾
////                if (start_flag == 1 && byte == 0x22) {
////                    end_flag = 1;  // 已接收到包尾
////                    break;  // 包尾到达，停止接收
////                }

////                // 如果接收到有效数据（在包头和包尾之间）
////                if (start_flag == 1 && end_flag == 0) {
////                    valid_data[data_idx++] = byte;  // 存储有效数据
////                }
////            }

////            // 如果接收到完整的有效数据包
////            if (start_flag == 1 && end_flag == 1) {
////                // 处理有效数据
////                if (valid_data[0] == 0x88 && valid_data[1] == 0x88) {
////                    if (stop_flag == 0) {
////                        stop_flag = 1;
////                    }
////                }
////                else if (valid_data[0] == 0x88 && valid_data[5] == 0x88) {
////                    X_Err = (valid_data[1] << 8) | valid_data[2];
////                    Y_Err = (valid_data[3] << 8) | valid_data[4];
////                    X_Measure = ((float)X_Err) / 10;
////                    Y_Measure = ((float)Y_Err) / 10;
////                    stop_flag = 0;

////                    // 过滤错误数据
////                    if (fabs(X_Measure) > 650 || fabs(Y_Measure) > 500) {
////                        X_Measure = 0;
////                        Y_Measure = 0;
////                    }
////                }
////                else if (valid_data[0] == 0x66 && valid_data[1] == 0x66) {   
////                    color_temp_value[num_color] = valid_data[2];
////                    num_color++;
////                    if (num_color == 9) {
////                        if (color_temp_value[0] == color_temp_value[1] && color_temp_value[1] == color_temp_value[2] && color_temp_value[2] == color_temp_value[3]) {
////                            true_color = color_temp_value[0];
////                        }
////                        num_color = 0;
////                        memset(color_temp_value, 5, 10);
////                    }
////                }

////                // 重置标志，准备接收下一个包
////                start_flag = 0;
////                end_flag = 0;
////            }
////        }
////    }

////    // 清空缓冲区并准备接收新的数据
////    memset(data_from_jetson_buf, 0, 10);
////    real_data_long = 0;
////    HAL_UART_Receive_DMA(&huart2, data_from_jetson_buf, DATA_JETSON_SIZE);
////    HAL_UART_IRQHandler(&huart2);
////}

