#include "elec_switch_task.h"

uint8_t Switch_1 = 0;
uint8_t Switch_2 = 0;
void Elec_Switch_Task(void)
{
	while(1){
		if(!HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_15)){
			Switch_1 = 1;
		}
		if(!HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_12)){
			Switch_2 = 1;
		}
		if((Switch_1 == 1)&&(Switch_2 == 1)){
			Switch_1 = Switch_2 = 0;//清零
			my_motor_param_val_new.Car_Speed_x = my_motor_param_val_new.Car_Speed_y = 
			my_motor_param_val_new.Speed_Correct_Value_New = 0;
			my_motor_param_val_new.Car_Direction_New = Go_Forward;
			Stepping_Motor_New.Motor_Acceleration_New = 0xFF;
			Motor_Go_New(&my_motor_param_val_new,Forward,Transmit_Speed,1);
			/*步进电机0x01不知道什么原因停不下来，因此单独再发一次指令*/
			Stepping_Motor_New.Motor_Address_New = 0x01;
			Stepping_Motor_New.Motor_Speed_New = 0;
			Motor_Speed_Control_New(&Stepping_Motor_New,&huart6);
			break;
		}
		/*如果出现异常状况：开关2比开关1先亮，应该及时清零*/
		if(((Switch_1 == 0)&&(Switch_2 == 1))){
			Switch_2 = 0; 
		}
		vTaskDelay(20);
	}
}
