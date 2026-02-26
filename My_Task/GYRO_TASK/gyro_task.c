#include "gyro_task.h"
#include "step_motor_task.h"
#include "string.h"
#include "stdio.h"
struct Gyro_Attitude attitude = {0};
uint8_t Gyro_Receive_Buf[SIZE_1] = {0};
uint8_t Cmd_Set_Zero_HWT101[5] = {0xFF, 0xAA, 0x76, 0x10, 0x00};
uint8_t Data_offset = 11;
uint8_t imu_rx_len = 0;//陀螺仪初始信息接收buf长度

	// 定义滑动平均滤波器的缓冲区


static float Yaw_Buf[WINDOW_SIZE] = {0};
static uint8_t index = 0;
static float sum_yaw = 0;
float Based_Yaw = 0;



QueueHandle_t g_xQueue_gyro; /* 陀螺仪队列 */

#define ITEM_SIZE sizeof(struct Gyro_Attitude)
// 大小为：队列长度 * 数据大小
 uint8_t ucQueueStorage[ QUEUE_GYRO_LENGTH * ITEM_SIZE ];
 // xQueueBuffer用来保存队列结构体
 StaticQueue_t xQueueBuffer;
void Gyro_Task(void *pvParameters)
{
	uint8_t temp_gyro_dma_count = 0;
	uint8_t real_gyro_rx_len = 0;
	
	
	HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_4);
	for(;;){
		if(__HAL_UART_GET_FLAG(&huart7,UART_FLAG_IDLE)!=RESET){
			__HAL_UART_CLEAR_IDLEFLAG(&huart7);
			HAL_UART_DMAStop(&huart7);
		
			temp_gyro_dma_count = __HAL_DMA_GET_COUNTER(&hdma_uart7_rx);
			real_gyro_rx_len = SIZE_1 - temp_gyro_dma_count;
			
			if(Gyro_Receive_Buf [0+Data_offset] == 0x55 && real_gyro_rx_len != 0)
		{
			uint8_t sum = 0;
			for (int i=0; i<10; i++)
				sum += Gyro_Receive_Buf[i+Data_offset];
			if (sum == Gyro_Receive_Buf[10+Data_offset])
			{
				if (Gyro_Receive_Buf[1+Data_offset] == 0x53)
				{
					//根据陀螺仪确定yaw
					attitude.yaw = 180.0* (float)((Gyro_Receive_Buf[7+Data_offset]<<8)|Gyro_Receive_Buf[6+Data_offset])/32768.0f;
					if(attitude.yaw>=360) attitude.yaw -= 360;
					else if(attitude.yaw<=0) attitude.yaw += 360;
					
					attitude.yaw_set = attitude.yaw + attitude.compensateZ;//设定上电时初始角为0
					//yaw_set [-180,180]逆时针方向变化
					if(attitude.yaw_set>=180) attitude.yaw_set -= 360;
					else if(attitude.yaw_set<=-180) attitude.yaw_set += 360;	
				}
			}
		}
		}
		printf("roll:%f  pitch:%f  yaw:%f\r\n",attitude.roll,attitude.pitch,attitude.yaw);
		memset(Gyro_Receive_Buf,0,real_gyro_rx_len);
		temp_gyro_dma_count = 0;
		real_gyro_rx_len = 0;
		
		HAL_UART_Receive_DMA(&huart7,Gyro_Receive_Buf,SIZE_1);
		HAL_UART_IRQHandler(&huart7);
		vTaskDelay(10);
	}
}

void UART7_IRQHandler(void)
{
	uint32_t temp = 0;
	if(__HAL_UART_GET_FLAG(&huart7,UART_FLAG_IDLE)!=RESET){
		__HAL_UART_CLEAR_IDLEFLAG(&huart7);
		HAL_UART_DMAStop(&huart7);
		temp = __HAL_DMA_GET_COUNTER(&hdma_uart7_rx);//获取DMA中未传输的数据个数
		imu_rx_len = SIZE_1 - temp; //总计数减去未传输的数据个数，得到已经接收的数据个数
		if(Gyro_Receive_Buf [0+Data_offset] == 0x55 && imu_rx_len != 0)
		{
			uint8_t sum = 0;
			for (int i=0; i<10; i++)
				sum += Gyro_Receive_Buf[i+Data_offset];
			if (sum == Gyro_Receive_Buf[10+Data_offset])
			{
				if (Gyro_Receive_Buf[1+Data_offset] == 0x53)
				{
					//根据陀螺仪确定yaw
					attitude.yaw = 180.0* (float)((Gyro_Receive_Buf[7+Data_offset]<<8)|Gyro_Receive_Buf[6+Data_offset])/32768.0f;
					if(attitude.yaw>=360) attitude.yaw -= 360;
					else if(attitude.yaw<=0) attitude.yaw += 360;
					
					attitude.yaw_set = attitude.yaw + attitude.compensateZ;//设定上电时初始角为0
					//yaw_set [-180,180]逆时针方向变化
					if(attitude.yaw_set>=180) attitude.yaw_set -= 360;
					else if(attitude.yaw_set<=-180) attitude.yaw_set += 360;	
					
					// 更新滑动平均滤波器缓冲区
//					sum_yaw -= Yaw_Buf[index]; // 减去即将被替换的数据
//					Yaw_Buf[index] = attitude.yaw_set;
//					sum_yaw += Yaw_Buf[index]; // 加上新的数据
//					index = (index + 1) % WINDOW_SIZE; // 更新索引
//					// 计算滑动平均值
//					Based_Yaw = sum_yaw / WINDOW_SIZE;
//					attitude.yaw = Based_Yaw;
					//发送
					xQueueSendFromISR(g_xQueue_gyro, &attitude, NULL);	
				}
			}
		}
//			if(Gyro_Receive_Buf[0] == 0x55)
//		{
//			uint8_t sum = 0;
//			for(int i=11;i<21;i++)
//				sum+=Gyro_Receive_Buf[i];
//			if(sum == Gyro_Receive_Buf[21])
//			{
//				if(Gyro_Receive_Buf[12] == 0x53)
//				{
//					attitude.yaw = 180.0*(short)((Gyro_Receive_Buf[18]<<8)|Gyro_Receive_Buf[17])/32768.0;
//					if(attitude.yaw>360) attitude.yaw -= 360;
//					else if(attitude.yaw<0) attitude.yaw += 360;
////					printf("imu :%f  %f  %f\r\n",imu.roll,imu.pitch,imu.yaw);
//					
//				}
//			}
//		}
//		if(Gyro_Receive_Buf[0] == 0x55 && imu_rx_len != 0)
//		{
//			uint8_t sum = 0;
//			for (int i=0; i<10; i++)
//				sum += Gyro_Receive_Buf[i];
//			if (sum == Gyro_Receive_Buf[10])
//			{
//				if (Gyro_Receive_Buf[2] == 0X01)
//				{
//					//根据陀螺仪的安装方向确定roll和pitch
//					attitude.roll  = 180.0* (float)((Gyro_Receive_Buf[5]<<8)|Gyro_Receive_Buf[4])/32768.0f;  
//					attitude.pitch = -180.0*(float)((Gyro_Receive_Buf[7]<<8)|Gyro_Receive_Buf[6])/32768.0f;
//					attitude.yaw   = 180.0* (float)((Gyro_Receive_Buf[9]<<8)|Gyro_Receive_Buf[8])/32768.0f;
//					if(attitude.yaw>=360) attitude.yaw -= 360;
//					else if(attitude.yaw<=0) attitude.yaw += 360;
//					
//					attitude.yaw_set = attitude.yaw + attitude.compensateZ;//设定上电时初始角为0
//					//yaw_set [-180,180]逆时针方向变化
//					if(attitude.yaw_set>=180) attitude.yaw_set -= 360;
//					else if(attitude.yaw_set<=-180) attitude.yaw_set += 360;

//				}
//			}
//		}
		
//		if(Gyro_Receive_Buf[0] == 0x55 && Gyro_Receive_Buf[1] == 0x55){
//			for(uint8_t j = 0; j < 10; j++)
//				sum += Gyro_Receive_Buf[j];
//			if(sum == Gyro_Receive_Buf[10] && Gyro_Receive_Buf[2] == 0x01){
//				attitude.roll = (float)((int16_t)(Gyro_Receive_Buf[5] << 8) | Gyro_Receive_Buf[4]) / 32768 * 180;
//				attitude.pitch = (float)((int16_t)(Gyro_Receive_Buf[7] << 8) | Gyro_Receive_Buf[6]) / 32768 * 180;
//				attitude.yaw = (float)((int16_t)(Gyro_Receive_Buf[9] << 8) | Gyro_Receive_Buf[8]) / 32768 * 180;
//			}
//		}
		
	}
//	printf("roll:%f  pitch:%f  yaw:%f\r\n",attitude.roll,attitude.pitch,attitude.yaw);
	memset(Gyro_Receive_Buf,0,imu_rx_len);
	imu_rx_len=0;
	HAL_UART_Receive_DMA(&huart7,Gyro_Receive_Buf,SIZE_1);
	HAL_UART_IRQHandler(&huart7);
}

void Gyro_Receive_Init(void)
{
	UART7->ICR = UART7->ICR | (0x01<<4);
	__HAL_UART_ENABLE_IT(&huart7,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart7,Gyro_Receive_Buf,SIZE_1);
	g_xQueue_gyro = xQueueCreateStatic( QUEUE_GYRO_LENGTH,
							ITEM_SIZE,
                            ucQueueStorage,
                            &xQueueBuffer ); 
//	vTaskDelay(1000);
//	uint8_t T_cnt = 0;
//		//陀螺仪置零
//		do{
//			HAL_UART_Transmit(&huart7,(uint8_t*)Cmd_Set_Zero_HWT101,sizeof(Cmd_Set_Zero_HWT101),0xffff);
//			vTaskDelay(100);
//			T_cnt ++;
//			if(T_cnt >= 20){//若硬件校正失败，使用软校正
//				beer_on();
//				gyro_set_0();
//				break;}
//		}
//		while(attitude.yaw_set != 0);
}

QueueHandle_t GetQueueIR(void)
{
	return g_xQueue_gyro;
}

float Get_Based_Yaw(void)
{
	float Yaw_Buf[10] = {0};
	float Based_Yaw = 0;
	float sum_yaw = 0;
	for(uint8_t i = 0; i < 10; i++){
		Yaw_Buf[i] = attitude.yaw_set;
		sum_yaw += Yaw_Buf[i];
		vTaskDelay(15);
	}
	Based_Yaw = sum_yaw / 10;
	
	HAL_GPIO_TogglePin(GPIOD,GPIO_PIN_7);//蜂鸣器响
	vTaskDelay(200);
	HAL_GPIO_TogglePin(GPIOD,GPIO_PIN_7);
	return Based_Yaw;
}

void gyro_set_0(void){
	float mpuZ_reset_val = 0;
	vTaskDelay(5000);

	for (int i=0; i<10; i++)
	{
		vTaskDelay(20);
		mpuZ_reset_val += attitude.yaw;
	}
	
	mpuZ_reset_val /= 10;
	mpuZreset(mpuZ_reset_val, 0);
}
void mpuZreset(float sensorangle ,float referangle)
{	
	float need2Turn;		

	need2Turn=referangle-sensorangle;				//实际所需转的角度
	if(need2Turn>180)	need2Turn -= 360;
  	else if(need2Turn<-180)	need2Turn += 360;
	attitude.compensateZ=need2Turn;
}

