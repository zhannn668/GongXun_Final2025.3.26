#include "grab_put_task.h"
#include "usart.h"
#include "math.h"
#include "motor_control_new.h"
#include "RQ_code.h"
#include "hash_table.h"
#include "step_motor_task.h"


#define angle 1900//2000


#define new_down_up_1 360*1.5   //360*1.3
#define new_down_up_2 360*4.68

#define new_down_up_put_down 360* 4.6      //放置物料360*4.38 
#define new_dwon_up_Palletizing 360*1.85		//执行码垛//360*2
#define new_down_up_zhuanpan 360*2.0

#define new_down_up_goodom 360*1.1       //360*0.7



uint8_t x_sucess_flag = 0;
uint8_t y_sucess_flag = 0;

int map[6][3] = {
/*red 1*/		{green,Go_Forward,angle*1},{blue,Go_Forward,angle*2.0},
/*green2*/	{red,Go_Behind,angle*1.0},{blue,Go_Forward,angle*1.0},
/*blue 3*/	{red,Go_Behind,angle*2.0},{green,Go_Behind,angle*1.0}
};

void goto_the_order(uint8_t position_temp, uint8_t order_position_temp,uint8_t correct_flag)
{	
	uint8_t dir2;
	if(position_temp == order_position_temp)
	{
		
	}
	else{
	uint8_t address = 0;
	for(int i = 0; i<2; i++){
		if(map[(position_temp-1)*2+i][0] == order_position_temp){
			address = (position_temp-1)*2+i;	
			break;
		}
	}
	
	Stepping_Motor_New.Motor_Acceleration_New = 100;
	Stepping_Motor_New.Check_Byte_New = 0x6B;
	my_motor_param_val_new.Car_Speed_x = 120;//120
	my_motor_param_val_new.Car_Speed_y = 0;
	my_motor_param_val_new.Car_Direction_New =map[address][1 ];
	Stepping_Motor_New.Motor_Position_New =  map[address][2];
	//Motor_Go_New(&my_motor_param_val_new,Forward,Transmit_Speed_Pulse,0);
	if(correct_flag == need_correct)
		{
			dir2 = (my_motor_param_val_new.Car_Direction_New == Go_Forward)? Forward :Behind;
			Motor_Runing_move_circle(my_motor_param_val_new.Car_Direction_New , dir2 , Stepping_Motor_New.Motor_Position_New ,temp_base_yaw,&my_motor_param_val_new, &Stepping_Motor_New);
		//	vTaskDelay(map[address][2]/angle*1000);
//			Motor_Runing_to(my_motor_param_val_new.Car_Direction_New ,dir2,Stepping_Motor_New.Motor_Position_New,0.5* Stepping_Motor_New.Motor_Position_New,temp_base_yaw,  &my_motor_param_val_new,&Stepping_Motor_New,use_pid);
		}
	else if(correct_flag == inneed_correct){
			Motor_Go_New(&my_motor_param_val_new,Forward,Transmit_Speed_Pulse,0);
		}
	}
	/*到达了目标地址，将目标地址赋值为当前地址*/
	Position_Circle = order_position_temp;
}

void goto_next_order(uint8_t position_temp, uint8_t order_position_temp,uint8_t correct_flag)
{	
	uint8_t dir2;
	if(position_temp == order_position_temp)
	{
		
	}
	else{
	uint8_t address = 0;
	for(int i = 0; i<2; i++){
		if(map[(position_temp-1)*2+i][0] == order_position_temp){
			address = (position_temp-1)*2+i;	
			break;
		}
	}
	
	Stepping_Motor_New.Motor_Acceleration_New = 100;
	Stepping_Motor_New.Check_Byte_New = 0x6B;
	my_motor_param_val_new.Car_Speed_x = 120;//120
	my_motor_param_val_new.Car_Speed_y = 0;
	my_motor_param_val_new.Car_Direction_New =map[address][1 ];
	Stepping_Motor_New.Motor_Position_New =  map[address][2];
	//Motor_Go_New(&my_motor_param_val_new,Forward,Transmit_Speed_Pulse,0);
	if(correct_flag == need_correct)
		{
			dir2 = (my_motor_param_val_new.Car_Direction_New == Go_Forward)? Forward :Behind;
			Motor_Runing_move_circle(my_motor_param_val_new.Car_Direction_New , dir2 , Stepping_Motor_New.Motor_Position_New ,temp_base_yaw,&my_motor_param_val_new, &Stepping_Motor_New);
		//	vTaskDelay(map[address][2]/angle*1000);
		}
	else if(correct_flag == inneed_correct){
			dir2 = (my_motor_param_val_new.Car_Direction_New == Go_Forward)? Forward :Behind;
			Motor_Go_New(&my_motor_param_val_new,dir2,Transmit_Speed_Pulse,0);
		}
	}
	/*到达了目标地址，将目标地址赋值为当前地址*/
//	Position_Circle = order_position_temp;
}

uint8_t last_true_color = 0;
/*抓取和放置任务*/
uint8_t Grab_Task(uint8_t the_first)
{
	Find_mode_Com(4);
	goodom(1);//储存仓 一号仓
	true_color = 0;
	//vTaskDelay(300);

	uint8_t cur = 1;
	uint8_t num = 0;
	uint8_t first_flag = 1;
	if(the_first == 4){
		first_flag = need_correct;
	}
	else if(the_first == 10){
		first_flag = need_correct;
	}
	
//	Motor_Up_Down(MOTOR_DOWN,600,360*2.5);//400  360*4.2
//vTaskDelay(1000);
	HashTable ht;
	hash_table_init(&ht);
	uint8_t last_color = 0;
	while(1)
	{	
		
			
		Find_mode_Com(1);//物料识别
		last_color = true_color;
		
		if(true_color == Grab_Order[num])
		{
			
			
			Find_mode_Com(3);
			hash_table_insert(&ht,true_color,cur);
			positioning(4);
			goodom(num + 1);
			Motor_Up_Down(MOTOR_DOWN,600,360*2.05);//400  360*4.2
			vTaskDelay(600);//必要的，防止移动距离较大，来不及下降1200
			catch_(2);      //抓
			vTaskDelay(400);//必要的，防止移动距离较大，来不及下降1200
			Motor_Up_Down(MOTOR_UP,600,new_down_up_recieve);//360*4.2  new_down_up_recieve
			vTaskDelay(300);	
			take_object_from();	
			action(2);//准备下一轮抓取
			catch_(4);//松开
			Motor_Up_Down(MOTOR_DOWN,600,360*2.5);//400  360*4.2
			vTaskDelay(600);
			if(num == 2){
				break;
			}
			if((cur != 1 && num != 0) || (cur == 1 && num != 0) ||(cur == 3 && num == 0)||(cur == 2 && num == 0)){
				if(cur - (hash_table_lookup(&ht,Grab_Order[num + 1])) > 1){
					goto_next_order(1, 3, first_flag);
					cur = 1;
				}
				else if(cur - (hash_table_lookup(&ht,Grab_Order[num + 1])) < -1){
					goto_next_order(3, 1,first_flag);
					cur = 3;
				}
				else if(cur - (hash_table_lookup(&ht,Grab_Order[num + 1])) == 1){	

					if(cur == 3){
						goto_next_order(1, 2,first_flag);
					}else if(cur == 2)
					{
						goto_next_order(2, 3,first_flag);
					}
					cur--;
				}
				else if(cur - (hash_table_lookup(&ht,Grab_Order[num + 1])) == -1)
				{

					if(cur == 2){
							goto_next_order(2, 1,first_flag);
					}
					else{
						goto_next_order(3, 2,first_flag);
					}
					cur++;
				}		
			}
			else if(cur == 1 && num == 0)
			{
					goto_next_order(3,2,first_flag);
					cur = 2;
			}

			num++;
			Find_mode_Com(1);//颜色识别
			
			while(last_color == true_color){
				vTaskDelay(2);
			}
			Find_mode_Com(4);
		}
		else if(true_color != Grab_Order[num])
		{
			Find_mode_Com(4);
			hash_table_insert(&ht,true_color,cur);
			if(cur == 1){
				goto_next_order(3,2,first_flag);
			}
			else if(cur == 2)
			{
				goto_next_order(2,1,first_flag);
				
			}
			Find_mode_Com(1);//颜色识别
			
			while(last_color == true_color){
				vTaskDelay(2);
			}
			Find_mode_Com(4);
			cur++;
			
		if(num > 2){
			break;
		}
		
	}
}

	return cur;
}

void goodom(uint8_t num)//max 2650
{
	if(num == 1)
	TIM3->CCR3 =940;//880
	else if(num == 2 )
	TIM3->CCR3 = 1780;//1710
	else if(num == 3)
	TIM3->CCR3 = 2620;//2570
	vTaskDelay(50);
}

void catch_(uint8_t num)//松开是减小
{
	if(num == 1)
	{
		TIM3->CCR4 = 1590;//松开1650
		vTaskDelay(150);//200
	}
	else if(num == 2)
	{
		TIM3->CCR4 = 1750;//抓取1785 初赛
//		TIM3->CCR4 = 1810;//抓取1810决赛
		vTaskDelay(250);//500
	}
	else if(num == 3)
	{
		TIM3->CCR4 = 1600;//微微松开（撞墙）
		vTaskDelay(200);
	}
	else if(num == 4)
	{
		TIM3->CCR4 = 1300;//侦察模式1450
		vTaskDelay(50);
	}
	else if(num == 5)
	{
		TIM3->CCR4 = 1500;//回收模式
		vTaskDelay(200);
	}
}


void action(uint8_t num)
{
	if(num == 1)
	{
		TIM1->CCR1 = 2115;//仓库2190
		vTaskDelay(800);//1000
	}
	else if(num == 2)
	{
		TIM1->CCR1 = 1290;//任务区//1280
		vTaskDelay(800);//1000
	}
	else if(num == 3)
	{
		TIM1->CCR1 = 2450;//reset
		vTaskDelay(800);//1000
	}
	
}


void Put_Task(void)
{
	for(uint8_t m = 0; m < 3; m++){
		Steer_PWM_Control(Turntable_Steer,780);//转盘转到放置物料的位置（此时从储存仓夹取）
		vTaskDelay(1500);
		
		Steer_PWM_Control(Clamp_Steer,1200);//夹爪闭合
		vTaskDelay(1500);
		
		Steer_PWM_Control(Turntable_Steer,2100);//转盘回转
		vTaskDelay(1500);
		
		Steer_PWM_Control(Clamp_Steer,900);//夹爪张开
		vTaskDelay(1500);
		
		if(m == 0){
			Steer_PWM_Control(Store_Steer,2300);
			vTaskDelay(1500);
		}
		if(m == 1){
			Steer_PWM_Control(Store_Steer,650);
			vTaskDelay(1500);
		}
	}
	Steer_PWM_Control(Store_Steer,1500);
	vTaskDelay(1500);
}

uint8_t catch_object_from_store(uint8_t num)//拿出来
{
	goodom(num);
	
	catch_(1);//松开
	action(1);//面向仓库
	Motor_Up_Down(MOTOR_DOWN,350,new_down_up_goodom);     //向下
	vTaskDelay(300);
	catch_(2);//抓紧
	Motor_Up_Down(MOTOR_UP,350,new_down_up_goodom);     //向上
	vTaskDelay(90);
	return 1;
}

uint8_t take_object_from(void)//放回去仓库
{
	action(1);//面向仓库
	
	Motor_Up_Down(MOTOR_DOWN,500,new_down_up_goodom);     //向下//350
	vTaskDelay(200);
	catch_(1);//松开
	vTaskDelay(300);
	Motor_Up_Down(MOTOR_UP,500,new_down_up_goodom);       // 向上//350
	vTaskDelay(400);
	return 1;
}

uint8_t catch_the_object(uint8_t mode)//圆盘抓取和半成品区抓起
{
	if(mode == 1)
	{
		catch_(4);
		Motor_Up_Down(MOTOR_DOWN,350,new_down_up_1);     //激流直下1.7---85mm
		vTaskDelay(450);
		catch_(2);    //掌握世界
		vTaskDelay(200);
		Motor_Up_Down(MOTOR_UP,350,new_down_up_1);       //一飞冲天
		
	}
	else if(mode == 2)
	{
		Motor_Up_Down(MOTOR_DOWN,400,new_down_up_2);     //激流直下
		vTaskDelay(950);
		catch_(2);    //掌握世界
		Motor_Up_Down(MOTOR_UP,400,new_down_up_2);       //一飞冲天
	}
	return 1;
}

uint8_t put_out_object(uint8_t mode)//码垛和平放
{
	action(2);
	if(mode == 2)//码垛
	{
		Motor_Up_Down(MOTOR_DOWN,350,new_dwon_up_Palletizing);     //激流直下
		vTaskDelay(600);
	    catch_(1);//放松
		Motor_Up_Down(MOTOR_UP,350,new_dwon_up_Palletizing);       //一飞冲天
	}
	else if(mode == 1)//平放
	{
		Motor_Up_Down(MOTOR_DOWN,400,new_down_up_put_down);     //激流直下
		vTaskDelay(800);//700
	    catch_(1);//放松
		Motor_Up_Down(MOTOR_UP,400,new_down_up_put_down);       //一飞冲天
	}
	else if(mode ==3)//转盘
	{
		Motor_Up_Down(MOTOR_DOWN,350,new_down_up_zhuanpan);     //激流直下
		vTaskDelay(600);
	   catch_(1);//放松
		Motor_Up_Down(MOTOR_UP,350,new_down_up_zhuanpan);       //一飞冲天
	
	}
	return 1;
}

void Find_mode_Com(uint8_t mode)//E14->6   E15->5
{
	uint8_t Tx_buf[3] = {0xaa,0,0xbb};
	uint8_t buf_cnt = sizeof(Tx_buf);
	
	if(mode == 1)//颜色识别
	{
//	 HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_SET);  //A15
//	 HAL_GPIO_WritePin(GPIOE,GPIO_PIN_15,GPIO_PIN_RESET);//B13
		Tx_buf[1] = 0x01;
		while(rec_success != 1)
		{
			HAL_UART_Transmit(&huart2,Tx_buf,buf_cnt,10);
			vTaskDelay(500);
		}
	}
	else if(mode == 2)//物料识别
	{
//	 HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_RESET);  
//	 HAL_GPIO_WritePin(GPIOE,GPIO_PIN_15,GPIO_PIN_SET);
		Tx_buf[1] = 0x02;
		while(rec_success != 2)
		{
			HAL_UART_Transmit(&huart2,Tx_buf,buf_cnt,10);
			vTaskDelay(500);
		}
	}
	else if(mode == 3)//圆环识别
	{
//	HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_SET);  
//	HAL_GPIO_WritePin(GPIOE,GPIO_PIN_15,GPIO_PIN_SET);
		Tx_buf[1] = 0x03;
		while(rec_success != 3)
		{
			HAL_UART_Transmit(&huart2,Tx_buf,buf_cnt,10);
			vTaskDelay(500);
		}
	}
	else if(mode == 4)//什么都不做
	{
//	HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_RESET);  
//	HAL_GPIO_WritePin(GPIOE,GPIO_PIN_15,GPIO_PIN_RESET);
		Tx_buf[1] = 0x04;
		while(rec_success != 4)
		{
			HAL_UART_Transmit(&huart2,Tx_buf,buf_cnt,10);
			vTaskDelay(500);
		}
	}
	else if(mode == 5)//找直线校准车身
	{
		Tx_buf[1] = 0x05;
			HAL_UART_Transmit(&huart2,Tx_buf,buf_cnt,10);
			vTaskDelay(500);
	}


}

void Car_Locate(float line,uint8_t select_speed,uint16_t time_out)
{
	uint16_t locate_time = 0;
	while(dis_to_aim> line){
	if(stop_flag == 1)
	{
		my_motor_param_val_new.Car_Direction_New = Go_Forward;
		Stepping_Motor_New.Motor_Acceleration_New = 50;
		my_motor_param_val_new.Car_Speed_x = 0;
		my_motor_param_val_new.Car_Speed_y = 0;
		Motor_Go_New(&my_motor_param_val_new,Forward,Transmit_Speed,0);	
	}
	else
	{
		Car_Correct(X_Measure,Y_Measure,select_speed);//nano传入测量值
		locate_time++;
		if(locate_time > time_out)
		{
			return ;
		}
	}
	vTaskDelay(1);
	}
	my_motor_param_val_new.Car_Direction_New = Go_Forward;
	Stepping_Motor_New.Motor_Acceleration_New = 50;
	my_motor_param_val_new.Car_Speed_x = 0;
	my_motor_param_val_new.Car_Speed_y = 0;
	Motor_Go_New(&my_motor_param_val_new,Forward,Transmit_Speed,0);	
}

void positioning(uint8_t num)
{
	float the_line = 0;
	uint16_t the_time = 0;
	uint16_t the_mouse = 0;
	uint16_t time_out = 0;
	if(num == 1)
	{
		the_line = 4.50;//7.5
		the_time = 0;//100
		time_out = 100;
		
	}
	else if(num == 2)//圆盘机处
	{
		the_line =7.0f;//1.0
		the_time = 0;//超时时间改短一点  500
		time_out = 150;
	}
	else if(num == 3)//初加工处
	{
		the_line = 2.0f;//5.0f
		the_time = 0;//300
		time_out = 400;
	}
	else if(num == 4)//随机物块定位初
	{
		the_line = 40.0f;//5.0f
		the_time = 0;//300
		time_out =40;
	}
	else{            //码垛不需要定位
		return ;
	}
	while(x_sucess_flag == 0){
		dis_to_aim = sqrt(pow((X_Measure-the_center_x),2) + pow((Y_Measure-the_center_y),2));
		Car_Locate(the_line,num,time_out);
		the_mouse++;
		
		if(dis_to_aim>=0&&dis_to_aim<the_line)
			x_sucess_flag = 1;//目标在范围内出循环
		
		if(the_mouse > the_time)//超时时间
		{
			break;
		}
		vTaskDelay(1);
	}
	my_motor_param_val_new.Speed_Correct_Value_New = 0;
	Clear_PID(2);
	my_motor_param_val_new.Car_Direction_New = Go_Forward;
	Stepping_Motor_New.Motor_Acceleration_New = 50;
	my_motor_param_val_new.Car_Speed_x = 0;
	my_motor_param_val_new.Car_Speed_y = 0;
	Motor_Go_New(&my_motor_param_val_new,Forward,Transmit_Speed,0);
	x_sucess_flag =0;//标志位归零
}

