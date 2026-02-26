#include "step_motor_task.h"
#include "stdio.h"
#include "RQ_code.h"
#include "jetson_nano.h"
#include "grab_put_task.h"
#include "motor_control_new.h"
int32_t temp_pulse = 0;
//static QueueHandle_t G_xQueue_gyro;
//static QueueSetHandle_t g_xQueueSetInput; /* 输入设备的队列集 */
//static QueueHandle_t true_gyro; /* 挡球板队列 */
extern QueueHandle_t g_xQueue_gyro; /* 陀螺仪队列 */
static struct Gyro_Attitude updata_attitude;
float yaw;
 #define GYRO_SIZE sizeof(struct Gyro_Attitude)
	 
 const TickType_t xTimerPeriod = 5;
 static TimerHandle_t Timer_acclerate;
 int temp = 0;
 uint16_t temp_speed = 0;
 uint32_t speed_now = 0;
 TimerParams_t params; //定时器参数
 
 InitTypeDef_Param_PID speed_correct;
 
 
#define Left_Acc 80
#define Left_Speed 40
#define Left_Dis OneCir_Pul*0.20//0.35
#define Angle 2000

#define Choose OneCir_Pul*3.75

float temp_base_yaw = 0;
float temp_base_yaw_first = 0;
float p_orignal,i_orignal,d_orignal = 0;
 //OneCir_Pul*6.1
/*每一段路对应的（累计）角度值*/    
//int32_t Distance_x[8] = {OneCir_Pul*6.75,  OneCir_Pul*2.9,   OneCir_Pul*3.75, OneCir_Pul*2.9,  OneCir_Pul*2.9, OneCir_Pul*1.1+OneCir_Dis*12.0 ,OneCir_Pul*6.75};//OneCir_Pul*7.28-OneCir_Dis*6
                                  //0               //1                             //2           //3        //4                //5              //6               //7           //8
int32_t Distance_x[9] = {OneCir_Pul*5.4,  OneCir_Pul*1.62+OneCir_Dis*14.0,   OneCir_Pul*6.85 ,  Choose ,     OneCir_Dis * 66 , OneCir_Pul*6.62, OneCir_Pul*2.91 ,OneCir_Dis*55,OneCir_Pul*3.6};
//int32_t Dis_Redution[8] = {OneCir_Pul*1.7,  OneCir_Pul*0.8,  OneCir_Pul*1.7, OneCir_Pul*0.7,  OneCir_Pul*0.7,  OneCir_Pul*1.0 , OneCir_Pul*1.7};
int32_t Dis_Redution[9] = {OneCir_Pul*2.5,       OneCir_Pul*1.0,             OneCir_Pul*1.6,  OneCir_Pul*0.6, OneCir_Dis * 20,  OneCir_Pul*1.8 ,   OneCir_Pul*1.0 ,OneCir_Dis*23 ,OneCir_Pul*1.2 };
int32_t temp_pulse_turn = 0;
uint8_t the_first = 1;
int32_t read_motor_position=0;
uint8_t Cmd_Set_Zero_HWT101_ceshi[5] = {0xFF, 0xAA, 0x76, 0x10, 0x00};
int go_right_flag;
int go_left_flag;
float correct_speed;
uint8_t now_num;
/*蜂鸣器叫*/
void beer_on(void)
{
	HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_SET);
  	vTaskDelay(150);
  	HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_RESET);
}
float L_Pluse;
/*路线测试代码*/
void Step_Motor_Task(void *pvParameters)
{
	/*初始设置*/
	//创建数据传输通道,
	g_xQueue_gyro = xQueueCreate(TRUE_GYRO_SIZE, GYRO_SIZE);
	xQueueReset(g_xQueue_gyro);//复位队列
	//创建加减速定时器

	
	
	vTaskDelay(1000);
	temp_base_yaw_first = temp_base_yaw = Get_Based_Yaw();
	beer_on();
//	xSemaphoreTake(xSemaphore_Set, portMAX_DELAY);
//	xSemaphoreTake(xSemaphore_Reset, port·MAX_DELAY);
	while(HAL_GPIO_ReadPin(GPIOD,GPIO_PIN_9)==SET)
	{
		vTaskDelay(5);
	}
	while(HAL_GPIO_ReadPin(GPIOD,GPIO_PIN_9)==RESET)
	{
		vTaskDelay(2);
	}
////	action(2);
////////	select_first_center(&the_center_x,&the_center_y,1);
////////	positioning(5);

	
////////////////	Find_mode_Com(2);//颜色识别
////////////	while(1){
////////////		vTaskDelay(2);
////////////	}
////////////	beer_on();
	
////////////	action(2);
////////////	catch_(4);
////////////	vTaskDelay(1000);
////////////	Find_mode_Com(3);//颜色识别
////////////	positioning(4);
////////////	beer_on();
////////////	Position_Circle = Grab_Task(4);
////////////	action(2);//准备下一轮抓取
////////////	catch_(2);
////////////	vTaskDelay(2000);
////////////	while(1){
////////////		vTaskDelay(2);
////////////	}
	
////////////	positioning(2);
////////////	beer_on();
////////////	
////////////		/**********抓完之后向左走一小段**********/
////////////	/*左平移一小段*/			
////////////	Stepping_Motor_New.Motor_Acceleration_New = Left_Acc;
////////////	my_motor_param_val_new.Car_Speed_x = 0;
////////////	my_motor_param_val_new.Car_Speed_y = Left_Speed+40;
////////////	my_motor_param_val_new.Car_Direction_New = Go_Left;
////////////	Stepping_Motor_New.Motor_Position_New = OneCir_Pul*0.40;
////////////	Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
////////////	vTaskDelay(700);//700
////////////		
////////////	Motor_Position_Set_0_New(0);	
////////////	vTaskDelay(100);
////////////		
////////////	if(Position_Circle == 1)
////////////	{
////////////		Position_Circle = red;
////////////	}
////////////	else if(Position_Circle == 3)
////////////	{
////////////		Position_Circle = red;
////////////	}
////////////	Distance_x[3] = Select_Position(Position_Circle,1);
////////////Motor_Runing(Go_Behind,Behind , OneCir_Dis * 95, OneCir_Pul*1.7, temp_base_yaw, &my_motor_param_val_new, &Stepping_Motor_New,no_pid);
////////////while(1){
////////////	vTaskDelay(2);
////////////}
////////////	

////////		Find_mode_Com(5);
////////			catch_(4);//松开
////////		action(2);//转盘任务区
////////	vTaskDelay(2000);
////////	while(line_error != 0)
////////	{
////////				beer_on();
////////		correct_line();
////////	}
////		turn90();
////		vTaskDelay(2000);
////		while(1)
////		{
////			
////			vTaskDelay(12);
////		}

////	
          Find_mode_Com(4);//什么都不做


	////////////////////////////////////////////////////////////////////////////////////////////////
////	while(1)
////	{
//////		int dis123 = OneCir_Pul*6.3;
//////		Motor_Runing(Go_Forward, Forward, Distance_x[3], Dis_Redution[0], temp_base_yaw, &attitude, &my_motor_param_val_new, &Stepping_Motor_New);
//////		while(1)
//////		{
//////			vTaskDelay(1);
//////		}
////		catch_(1);
////		action(1);
////		goodom(1);
////	}
	
	////////////////////////////////////////////////////////////////////////////////////////////////
	/*向左走一小段*/
	Stepping_Motor_New.Motor_Acceleration_New = 200;
	my_motor_param_val_new.Car_Speed_x = 80;//0
	my_motor_param_val_new.Car_Speed_y = 80;//80
	my_motor_param_val_new.Car_Direction_New = Go_Left_Forward;//Go_Left
	Stepping_Motor_New.Motor_Position_New = OneCir_Dis*35;
	Motor_Go_New(&my_motor_param_val_new,Left_Forward,Transmit_Speed_Pulse,1);//Go_Left_Right
	/*捕获电机脉冲数*/
	vTaskDelay(5);
	Stepping_Motor_New.Motor_Address_New = 0x01;//第个轮子编码值
	while(1){
		read_motor_position=Read_Motor_Real_Position_New(&Stepping_Motor_New,&huart6);
		if(read_motor_position+1>= OneCir_Dis*35*0.1125){
			vTaskDelay(2);
			break;
		}
		vTaskDelay(1);
	}
	Motor_Position_Set_0_New(0);//清空了一次编码值
	vTaskDelay(100);
	
	
	//角度朝里是加，朝外是减
	/*开始进入设定路线*/
	for(uint8_t num = 1; num <= 15 ; num++)
	{

			switch(num) {
		case 1: //去二维码
			Motor_Runing(Go_Forward, Forward, Distance_x[0], Dis_Redution[0], temp_base_yaw, &my_motor_param_val_new, &Stepping_Motor_New,use_pid);
			break;
			
		case 2: //回十字路口右
			vTaskDelay(900);
			Motor_Runing(Go_Behind,Behind , Distance_x[1], Dis_Redution[1], temp_base_yaw,  &my_motor_param_val_new, &Stepping_Motor_New,no_pid);
			break;
		
		case 10:
			Motor_Runing(Go_Behind,Behind , Distance_x[7], Dis_Redution[7], temp_base_yaw,  &my_motor_param_val_new, &Stepping_Motor_New,use_pid);
			break;
		
		case 3://回十字路口左
			Motor_Runing(Go_Forward,Forward , Distance_x[2], Dis_Redution[2], temp_base_yaw, &my_motor_param_val_new, &Stepping_Motor_New,use_pid);
			break;	
		
		case 11:
			Motor_Runing(Go_Behind,Behind , Distance_x[3], Dis_Redution[3], temp_base_yaw,  &my_motor_param_val_new, &Stepping_Motor_New,no_pid);
			break; 
		
		case 5://去左下角
			Motor_Runing(Go_Behind,Behind , Distance_x[3], Dis_Redution[3], temp_base_yaw,  &my_motor_param_val_new, &Stepping_Motor_New,no_pid);
//		right_go(Distance_x[3]+ OneCir_Dis*5);
			break; 
		
		case 12:			
		case 6://去加工区
			Motor_Runing(Go_Behind,Behind , Distance_x[4], Dis_Redution[4], temp_base_yaw,  &my_motor_param_val_new, &Stepping_Motor_New,use_pid);
			break;
		
		case 13:
		case 7://十字路口右
			Motor_Runing(Go_Behind,Behind , Distance_x[5], Dis_Redution[5], temp_base_yaw,  &my_motor_param_val_new, &Stepping_Motor_New,use_pid);//NO_PID
			break;
		
		case 15://回家
			Motor_Runing(Go_Forward,Forward , Distance_x[8], Dis_Redution[8], temp_base_yaw,  &my_motor_param_val_new, &Stepping_Motor_New,use_pid);			
			break;
		
		case 9://去右下角
			Motor_Runing(Go_Behind,Behind , Distance_x[6], Dis_Redution[6], temp_base_yaw,  &my_motor_param_val_new, &Stepping_Motor_New,use_pid);//no_pid
			break;
		
		default:
			// 处理默认情况，如果需要的话
			break;
	        }
//		/***********回家**************/
		now_num = num;
		if(num == 15)
		{
			Stepping_Motor_New.Motor_Acceleration_New = 30;
			my_motor_param_val_new.Car_Speed_x = 0;
			my_motor_param_val_new.Car_Speed_y = 50;//15
			my_motor_param_val_new.Car_Direction_New = Go_Right;
			Stepping_Motor_New.Motor_Position_New = OneCir_Pul*1.0-OneCir_Dis*17;//0.9
			Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
			vTaskDelay(500);
			
//			Stepping_Motor_New.Motor_Acceleration_New = 50;
//			my_motor_param_val_new.Car_Speed_x = 50;//13
//			my_motor_param_val_new.Car_Speed_y = 0;
//			my_motor_param_val_new.Car_Direction_New = Go_Behind;
//			Stepping_Motor_New.Motor_Position_New = OneCir_Pul*0.6;
//			Motor_Go_New(&my_motor_param_val_new,Forward,Transmit_Speed_Pulse,1);	
		}
		
		
		
		/*****************************/	
		/*进入原料区抓取模式*/
		if(num==4 || num ==10){
		
		catch_(4);//侦察,打开一点不然会碰到
		action(2);//转盘任务区
		
		Motor_Up_Down(MOTOR_DOWN,600,360*2.5);//400  360*4.2
		vTaskDelay(500);
		Find_mode_Com(3);//圆环识别
//		vTaskDelay(300);等轮子停下来让靠近明显一点
		Stepping_Motor_New.Motor_Acceleration_New = 50;//30
		my_motor_param_val_new.Car_Speed_x = 0;
		my_motor_param_val_new.Car_Speed_y = 20;//速度30
		my_motor_param_val_new.Car_Direction_New = Go_Right;
		Stepping_Motor_New.Motor_Position_New = Left_Dis;
		Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
			
		if(num == 4){
			positioning(4);
			vTaskDelay(100);
			Position_Circle = green;
			goto_the_order(Position_Circle,blue,need_correct);
		}else if(num == 10)
		{
			vTaskDelay(500);
			the_center_x = x_y_center[2][0];
			the_center_y = x_y_center[2][1];	
			Grab_Order[0] = Grab_Order[3];
			Grab_Order[1] = Grab_Order[4];
			Grab_Order[2] = Grab_Order[5];
		}
		
		positioning(4);
		Position_Circle = Grab_Task(num);
		catch_(4);
		beer_on();
		
			/**********抓完之后向左走一小段**********/
		/*左平移一小段*/			
		Stepping_Motor_New.Motor_Acceleration_New = Left_Acc;
		my_motor_param_val_new.Car_Speed_x = 0;
		my_motor_param_val_new.Car_Speed_y = Left_Speed+40;
		my_motor_param_val_new.Car_Direction_New = Go_Left;
		Stepping_Motor_New.Motor_Position_New = OneCir_Pul*0.40;
		Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
		vTaskDelay(700);//700

		
		if(Position_Circle == 1)
		{
			Position_Circle = blue;
		}
		else if(Position_Circle == 3)
		{
			Position_Circle = red;
		}
		Distance_x[3] = Select_Position(Position_Circle,1);
		goodom(1);//归位,避免出界
		Motor_Up_Down(MOTOR_UP,600,360*2.5);
		
		}
		/****************************/
		/*粗加工区或暂存区放置和抓取物料,并且根据圆环的颜色确定Distance[3]的值*/
		if(num == 6 || num ==12)//粗加工区
		{
			/*-----------------以绿色圆环作为定位，不做其他动作---------------------------*/
		 
		 catch_(4);//松开
		 Find_mode_Com(3);//圆环识别
			
		 //用来防止看不见
			beer_on();
//			vTaskDelay(500);//等轮子停下来让靠近明显一点
			Stepping_Motor_New.Motor_Acceleration_New = 80;//30
			my_motor_param_val_new.Car_Speed_x = 0;
			my_motor_param_val_new.Car_Speed_y = 20;//速度30
			my_motor_param_val_new.Car_Direction_New = Go_Right;
			Stepping_Motor_New.Motor_Position_New = OneCir_Pul*0.36;
			Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);

			
		 Position_Circle = green;
		 goto_the_order(Position_Circle,Grab_Order[0],inneed_correct);
		 Motor_Up_Down(1,350,local_down);//down: 1   high: 360*0.3凑近点看
	     vTaskDelay(1500);
		 select_first_center(&the_center_x,&the_center_y,Position_Circle);
		 catch_(4);//松开

		 positioning(3);

		 Motor_Up_Down(0,350,local_down);//down: 0   high: 360*0.3 
		 vTaskDelay(200);
		 beer_on();//完成定位
		 Find_mode_Com(4);
		
/*-------------------调整完毕后前往目标区域，第一个目标------------------------------------*/			

		catch_object_from_store(1);
		put_out_object(1);
		vTaskDelay(100);//等待爪子升起一点
		/*左平移一小段*/
//		Stepping_Motor_New.Motor_Acceleration_New = Left_Acc;
//		my_motor_param_val_new.Car_Speed_x = 0;
//		my_motor_param_val_new.Car_Speed_y = Left_Speed;
//		my_motor_param_val_new.Car_Direction_New = Go_Left;
//		Stepping_Motor_New.Motor_Position_New = Left_Dis;
//		Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
//		vTaskDelay(600);
		
/*---------------------第二个目标------------------------------------*/	
		//Find_mode_Com(4);
		goto_the_order(Position_Circle,Grab_Order[1],need_correct);
		vTaskDelay(900);//1000
		catch_(4);//松开
		//选中心
		select_first_center(&the_center_x,&the_center_y,Position_Circle);
//		vTaskDelay(500);
		Motor_Up_Down(1,350,local_down);//down: 1   high: 360*0.3
		vTaskDelay(700);
		Find_mode_Com(3);
		vTaskDelay(500);
		
		positioning(3);
		Motor_Up_Down(0,350,local_down);//down: 0   high: 360*0.3 
		vTaskDelay(200);
		
		beer_on();
		catch_object_from_store(2);
		put_out_object(1);
		Find_mode_Com(4);
		vTaskDelay(100);//等待爪子升起一点
/*-------------------第三个目标-----------------------------*/
		  
		goto_the_order(Position_Circle,Grab_Order[2],inneed_correct);
		catch_(4);//松开
		vTaskDelay(1300);		
		Motor_Up_Down(1,350,local_down);//down: 1   high: 360*0.3
		vTaskDelay(800);//1600
		Find_mode_Com(3);
		
		vTaskDelay(500);
		//选中心
		select_first_center(&the_center_x,&the_center_y,Position_Circle);
		
		positioning(3);
		Motor_Up_Down(0,350,local_down);//down: 0   high: 360*0.3 
		vTaskDelay(200);
		
		beer_on();		
		catch_object_from_store(3);
		put_out_object(1);
		vTaskDelay(100);//等待爪子升起一点
        /*左平移一小段*/			
		Stepping_Motor_New.Motor_Acceleration_New = Left_Acc;
		my_motor_param_val_new.Car_Speed_x = 0;
		my_motor_param_val_new.Car_Speed_y = Left_Speed;
		my_motor_param_val_new.Car_Direction_New = Go_Left;
		Stepping_Motor_New.Motor_Position_New = OneCir_Pul*0.025;
		Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
		vTaskDelay(300);
		/*回收物料*/
		Recieve_object();
		temp_base_yaw +=1;

	  }
		
		
		uint8_t last_true_color = 0;
	
		if(num == 8 || num == 14)//物料盘存储
		{
			catch_(4);//侦察,打开一点不然会碰到
			action(2);//转盘任务区			
			Find_mode_Com(2);//物料定位//2
			vTaskDelay(300);
			beer_on();
			the_center_x = x_y_center[7][0];
			the_center_y = x_y_center[7][1];	
			positioning(2);
			
			goodom(1);//储存仓 一号仓
			Find_mode_Com(1);//颜色识别
			//vTaskDelay(300);
			/*避免用来定位的物料的颜色与第一个要抓取颜色一样，然后直接抓取的情况*/
			true_color = 0;
			last_true_color = true_color;
			while(last_true_color == true_color)
			{
				vTaskDelay(2);
			}
			/****************/
			while(true_color !=Grab_Order[0])//第一个物块
			{
				vTaskDelay(2);
			}
			//vTaskDelay(800);
			Find_mode_Com(4);//关闭识别模式
			/*-------------------调整完毕后第一个目标------------------------------------*/
			catch_object_from_store(1);
			put_out_object(3);//到物料盘上的高度要改/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
			
			/*-------------------调整完毕后第二个目标------------------------------------*/
			catch_(4);//侦察,打开一点不然会碰到
			goodom(2);//储存仓 二号仓
			true_color = 0;
			vTaskDelay(2500);
			Find_mode_Com(1);
			while(true_color !=Grab_Order[1])//第一个物块
			{
				vTaskDelay(2);
			}
			//vTaskDelay(800);
			Find_mode_Com(4);//关闭识别模式
			catch_object_from_store(2);
			put_out_object(3);//到物料盘上的高度要改/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
			/*-------------------调整完毕后第三个目标------------------------------------*/
			catch_(4);//侦察,打开一点不然会碰到
			goodom(3);//储存仓 二号仓
			true_color = 0;
			vTaskDelay(2500);
			Find_mode_Com(1);
			while(true_color !=Grab_Order[2])//第一个物块
			{
				vTaskDelay(2);
			}
			//vTaskDelay(800);
			Find_mode_Com(4);//关闭识别模式
			catch_object_from_store(3);
			put_out_object(3);//到物料盘上的高度要改/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
			
			
			action(2);//转盘任务区
			goodom(1);//仓库1
			/**********抓完之后向左走一小段**********/
			Stepping_Motor_New.Motor_Acceleration_New = Left_Acc;
			my_motor_param_val_new.Car_Speed_x = 0;
			my_motor_param_val_new.Car_Speed_y = Left_Speed;
			my_motor_param_val_new.Car_Direction_New = Go_Left;
			Stepping_Motor_New.Motor_Position_New = OneCir_Pul*0.25;
			Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
			vTaskDelay(650);
				/********************************/
			Motor_Position_Set_0_New(0);
			vTaskDelay(100);
			//temp_base_yaw = Get_Based_Yaw();//重新看一次？
			
			
			vTaskDelay(100);


}
		/***********************************/
		

		
		/*进入左转弯模式*/
		if( num == 2 || num == 3){
			temp_base_yaw += 90;
			if(temp_base_yaw > 360){
				temp_base_yaw -= 360;
			}
			Stepping_Motor_New.Motor_Acceleration_New = 200;
			Motor_Turn_New(Turn_Left,Transmit_Speed_Pulse,100,OneCir_Pul*1.272);
			vTaskDelay(1000);
			Motor_Position_Set_0_New(0);//转弯之后角度也要清零
			vTaskDelay(100);
			}
////		/***************************/
		/*进入右转弯模式*/
		if(num==5 || num==6 ||num==7 || num == 9 || num == 11 || num == 12 || num ==13 ) {
			
			temp_base_yaw = temp_base_yaw - 90;
			if(temp_base_yaw < 360){
				temp_base_yaw += 360;
			}
			Stepping_Motor_New.Motor_Acceleration_New = 200;
			Motor_Turn_New(Turn_Right,Transmit_Speed_Pulse,100,OneCir_Pul*1.272);
			vTaskDelay(1000);
			Motor_Position_Set_0_New(0);//转弯之后角度也要清零
			vTaskDelay(100);
		
		}
			
		
//		/*第一轮跑完之后，需要做一些处理*/
//		if(num == 7){
//			temp_base_yaw = temp_base_yaw_first-5;//加开始时的陀螺仪初始角度重新赋值给当前状态
//			Motor_Position_Set_0_New(0);//轮子电机角度清零
//			Distance_x[0] = Distance_x[0] - 1500;
//			vTaskDelay(100);
//		}	
		/*****************************/
		
		/*最后一段路跑完（包括转弯），第二个小灯亮起，删除电机任务*/
//		if(num == 14){
//			HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_5);
//			vTaskDelay(200);
//			vTaskDelete(Step_motor_Task_Handler);
//		}
	}
}

void left_go(int32_t dis) 
{
	Stepping_Motor_New.Motor_Acceleration_New = Left_Acc;
	my_motor_param_val_new.Car_Speed_x = 0;
	my_motor_param_val_new.Car_Speed_y = Left_Speed + 40;
	my_motor_param_val_new.Car_Direction_New = Go_Left;
	Stepping_Motor_New.Motor_Position_New = dis;
	Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
}

void right_go(int32_t dis) 
{
	Stepping_Motor_New.Motor_Acceleration_New = Left_Acc;
	my_motor_param_val_new.Car_Speed_x = 0;
	my_motor_param_val_new.Car_Speed_y = Left_Speed + 40;
	my_motor_param_val_new.Car_Direction_New = Go_Right;
	Stepping_Motor_New.Motor_Position_New = dis;
	Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
	go_right_flag = 1;
}
void turn90(void)
{
	temp_base_yaw = temp_base_yaw + 90;
	Motor_Turn_New(Turn_Left,Transmit_Speed_Pulse,100,OneCir_Pul*1.266);
  vTaskDelay(1000);
	Motor_Position_Set_0_New(0);//转弯之后角度也要清零
}

int32_t Select_Position(uint8_t Color, uint8_t Area)
{
    int32_t distance_color = 0;
    switch (Area)
    {
        case 1:
            switch (Color)
            {
                case 1:
                    distance_color = OneCir_Pul * 2.45;//2.9
                    break;
                case 2:
                    distance_color =  OneCir_Pul * 2.45 +2300;
                    break;
                case 3:
                    distance_color =  OneCir_Pul * 2.45+ 4600;
                    break;
                default:
                    
                    break;
            }
            break;
            
        case 2:
            switch (Color)
            {
                case 1:
                    distance_color = OneCir_Dis * 71;//3.00
                    break;
                case 2:
                    distance_color = OneCir_Dis * 89;
                    break;
                case 3:
                    distance_color = OneCir_Dis * 98;
                    break;
                default:
                   
                    break;
            }
            break;
            
        case 3:
            switch (Color)
            {
                case 1:
                    distance_color = OneCir_Pul * 2.75;//+Angle*2;//4.6
                    break;
                case 2:
                    distance_color = OneCir_Pul * 3.50;//+Angle;//4
                    break;
                case 3:
                    distance_color = OneCir_Pul * 4.25;
                    break;
                default:
                    
                    break;
            }
            break;
            
        default:
            // Handle unexpected Area values if needed
            break;
    }
    
    return distance_color;
}

void Motor_Speed_Reduce(uint16_t R_Acc,uint16_t R_Speed)
{
	Stepping_Motor_New.Motor_Acceleration_New = R_Acc;
	my_motor_param_val_new.Car_Speed_x = R_Speed;
	Motor_Go_New(&my_motor_param_val_new,Forward,Transmit_Speed,0);
}

void Recieve_object(void)
{
	/*************回收第一个物料************/
	catch_(5);
	goto_the_order(Position_Circle,Grab_Order[0],inneed_correct);
	
	vTaskDelay(600);
	Motor_Up_Down(MOTOR_DOWN,600,new_down_up_recieve);//400  360*4.2
	
	goodom(1);
	vTaskDelay(600);//必要的，防止移动距离较大，来不及下降1200
	catch_(2);
	Motor_Up_Down(MOTOR_UP,600,new_down_up_recieve);//360*4.2
	vTaskDelay(300);
	take_object_from();
	goto_the_order(Position_Circle,Grab_Order[1],inneed_correct);//抓起来就走

	action(2);//准备下一轮抓取
/**********************回收第二个物料**************************/
	
    catch_(5);     //放开爪子
	Motor_Up_Down(MOTOR_DOWN,600,new_down_up_recieve);
	goodom(2);
	vTaskDelay(600);//1100
	catch_(2);
	Motor_Up_Down(MOTOR_UP,600,new_down_up_recieve);
	vTaskDelay(300);
	take_object_from();
	goto_the_order(Position_Circle,Grab_Order[2],inneed_correct);//抓起来就走

	action(2);//准备下一轮抓取
	
/************************回收第三个物料************************/
	catch_(5);     //放开爪子
	Motor_Up_Down(MOTOR_DOWN,600,new_down_up_recieve);
	goodom(3);
	vTaskDelay(600);
	catch_(2);
	Motor_Up_Down(MOTOR_UP,600,new_down_up_recieve);
	take_object_from();
	vTaskDelay(400);

	action(2);//准备下一轮抓取
	catch_(4);
	positioning(4);//最后一个物料抓完后，定位后再回到绿色,这个定位可以粗糙一点
	goto_the_order(Position_Circle,green,inneed_correct);
	vTaskDelay(800);
	positioning(4);
	
	
	/*左平移一小段*/			
	Stepping_Motor_New.Motor_Acceleration_New = Left_Acc;
	my_motor_param_val_new.Car_Speed_x = 0;
	my_motor_param_val_new.Car_Speed_y = Left_Speed+40;
	my_motor_param_val_new.Car_Direction_New = Go_Left;
	Stepping_Motor_New.Motor_Position_New = OneCir_Pul*0.40;
	Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
	vTaskDelay(700);//700
	  
	Motor_Position_Set_0_New(0);	
	vTaskDelay(100);
		
	//Distance_x[4] = Select_Position(Position_Circle,2);
	goodom(1);//归位,避免出界
		
}

void Motor_Runing(uint8_t dir_1 , uint8_t dir_2,  int32_t Dis, int32_t Dis_redu ,float Goal,  struct My_Motor_Param_New *Car_Param,struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,uint8_t pid_flag)
{
	if(pid_flag == use_pid){
		float cerrect_speed=0;
		int32_t temp_pulse = 0;
		
		Motor_Position_Set_0_New(0);//轮子电机角度清零
		vTaskDelay(100);
		if(dir_1==Go_Forward){
			
			Car_Param->Car_Direction_New = dir_1;
			Stepping_Motor_Wheel->Motor_Acceleration_New = 220;
			Car_Param->Car_Speed_y = 0;		
			/*陀螺仪PID调节过程*/
			
			my_motor_param_val_new.Speed_Correct_Value_New = 0;
			Clear_PID(1);
			while(1){
					if(add_speed_flag==0)
					{
						Car_Param->Car_Speed_x = 150;
					}
					else
					{
						Car_Param->Car_Speed_x = 240;//135
					}
					cerrect_speed=Get_Correct_Speed(Goal);
					Car_Param->Speed_Correct_Value_New = cerrect_speed;
					Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
				
	//			HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_9);//若一直在速度校正，则此小灯一直闪烁
				
				
				/*如果小车的第一个电机脉冲大于一个值（调试出来），则停车并跳出循环*/
				Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
				temp_pulse = Read_Motor_Real_Position_New(Stepping_Motor_Wheel,&huart6);//获取脉冲
				//temp_speed = Read_Motor_Real_Speed_New(Stepping_Motor_Wheel,&huart6);//获取速度
				//speed_now = temp_speed;
				if(temp_pulse >= (Dis-Dis_redu)*0.1125){
					Stepping_Motor_Wheel->Motor_Acceleration_New = 230;
					//Motor_Speed_Reduce(150,70);//开始减速，减速的加速度为100，减速的速度为70
	//				xTimerStart(Timer_acclerate,0);//开启定时器减速
	//				params.deceleration = 5;
	//				params.now_speed = temp_speed;
	//				params.target_speed = 70;
					
					//Car_Param->Car_Speed_x = params.now_speed;//设小基础速度
					Car_Param->Car_Speed_x = 80;
					//Car_Param->Speed_Correct_Value_New = cerrect_speed;
						Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
				}
				if(temp_pulse >= Dis*0.1125)
				{
					//xTimerStop(Timer_acclerate,0);	
					Stepping_Motor_Wheel->Motor_Acceleration_New = 245;
					Car_Param->Car_Speed_x = 0;
					//Car_Param->Speed_Correct_Value_New = 0;
					Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
					
					speed_correct.Kp = Gyro_Correct_Param_PID.Kp;
					speed_correct.Ki = Gyro_Correct_Param_PID.Ki;
					speed_correct.Kd = Gyro_Correct_Param_PID.Kd;
					Gyro_Correct_Param_PID.Kp = 0.4;
					Gyro_Correct_Param_PID.Ki = 0;
					Gyro_Correct_Param_PID.Kd = 5;//3
					while(1){
						Stepping_Motor_Wheel->Motor_Address_New = 0x01;
						temp_speed = Read_Motor_Real_Speed_New(Stepping_Motor_Wheel,&huart6);//获取速度
						cerrect_speed=Get_Correct_Speed(Goal);
						Car_Param->Speed_Correct_Value_New = cerrect_speed;
						Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
						if(temp_speed <= 30)
						{
							Car_Param->Car_Speed_x = 0;
							Car_Param->Speed_Correct_Value_New = 0 ;
							Stepping_Motor_Wheel->Motor_Acceleration_New = 225;
							Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
							break;
						}
					}
					//Motor_Stop();
					vTaskDelay(200);
					Motor_Stop();
					Gyro_Correct_Param_PID.Kp = speed_correct.Kp;
					Gyro_Correct_Param_PID.Ki = speed_correct.Ki;
					Gyro_Correct_Param_PID.Kd = speed_correct.Kd;
					break;
				}
				HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_SET);
				vTaskDelay(10);
			}
			Car_Param->Speed_Correct_Value_New = 0;
			Clear_PID(1);
			HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_RESET);
			/********************************/
			
			/*每一个节点都将电机的角度清零*/
			Motor_Position_Set_0_New(0);
			vTaskDelay(100);
			return ;
		}
		if(dir_1==Go_Behind)
		{
			
			Car_Param->Car_Direction_New = dir_1;
			Stepping_Motor_Wheel->Motor_Acceleration_New = 220;    
			Car_Param->Car_Speed_x = 240;//240
			Car_Param->Car_Speed_y = 0;		
			/*陀螺仪PID调节过程*/
			my_motor_param_val_new.Speed_Correct_Value_New = 0;
			Clear_PID(1);
			while(1){
				if(add_speed_flag==0)
				{
					Car_Param->Car_Speed_x = 50;
				}
				else
				{
					Car_Param->Car_Speed_x = 240;//135
				}
				cerrect_speed=Get_Correct_Speed(Goal);
				Car_Param->Speed_Correct_Value_New = cerrect_speed;
				Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
				
				/*如果小车的第一个电机脉冲大于一个值（调试出来），则停车并跳出循环*/
				Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
				temp_pulse = Read_Motor_Real_Position_New(Stepping_Motor_Wheel,&huart6);
				if(temp_pulse <= -(Dis-Dis_redu)*0.1125){
				//	Motor_Speed_Reduce(150,70);//开始减速，减速的加速度为100，减速的速度为70
					Stepping_Motor_Wheel->Motor_Acceleration_New = 200;
					Car_Param->Car_Speed_x = 50;//设小基础速度
					
					Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
				}
				if(temp_pulse <= -Dis*0.1125)
				{				
					Stepping_Motor_Wheel->Motor_Acceleration_New = 235;
					Car_Param->Car_Speed_x = 0;
					//Car_Param->Speed_Correct_Value_New = 0;
					Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
					
					speed_correct.Kp = Gyro_Correct_Param_PID.Kp;
					speed_correct.Ki = Gyro_Correct_Param_PID.Ki;
					speed_correct.Kd = Gyro_Correct_Param_PID.Kd;
					Gyro_Correct_Param_PID.Kp = 0.8;
					Gyro_Correct_Param_PID.Ki = 0;
					Gyro_Correct_Param_PID.Kd = 3;
					while(1){
						Stepping_Motor_Wheel->Motor_Address_New = 0x01;
						temp_speed = Read_Motor_Real_Speed_New(Stepping_Motor_Wheel,&huart6);//获取速度
						cerrect_speed=Get_Correct_Speed(Goal);
						Car_Param->Speed_Correct_Value_New = cerrect_speed;
						Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
						if(temp_speed <= 30)
						{
							Car_Param->Car_Speed_x = 0;
							Car_Param->Speed_Correct_Value_New = 0 ;
							Stepping_Motor_Wheel->Motor_Acceleration_New = 225;
							Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
							break;
						}
					}
					//Motor_Stop();
					vTaskDelay(200);
					Motor_Stop();
					Gyro_Correct_Param_PID.Kp = speed_correct.Kp;
					Gyro_Correct_Param_PID.Ki = speed_correct.Ki;
					Gyro_Correct_Param_PID.Kd = speed_correct.Kd;				
					break;
				}
				HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_SET);
				vTaskDelay(10);
			}
			Car_Param->Speed_Correct_Value_New = 0;
			Clear_PID(1);
			HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_RESET);
			/********************************/
			
			/*每一个节点都将电机的角度清零*/
			Motor_Position_Set_0_New(0);
			vTaskDelay(100);
			return ;
			
		}
		}
	else if(pid_flag == no_pid)
	{
		Motor_Position_Set_0_New(0);//轮子电机角度清零
		vTaskDelay(100);
		
		Stepping_Motor_New.Motor_Acceleration_New = 220;
		my_motor_param_val_new.Car_Speed_x = 220;
		my_motor_param_val_new.Car_Speed_y = 0;
		my_motor_param_val_new.Car_Direction_New = dir_1;
		Stepping_Motor_New.Motor_Position_New = Dis;
		Motor_Go_New(&my_motor_param_val_new,dir_2,Transmit_Speed_Pulse,1);
		/*捕获电机脉冲数*/
		vTaskDelay(5);
		Stepping_Motor_New.Motor_Address_New = 0x01;//第个轮子编码值
		
					if(dir_1 == Go_Forward){
				while(1){
					Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
					read_motor_position=Read_Motor_Real_Position_New(&Stepping_Motor_New,&huart6);
				if(read_motor_position>= Dis*0.1125){
					break;
				}
			}
			} else if(dir_1 == Go_Behind){
				while(1){
				Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
				read_motor_position=Read_Motor_Real_Position_New(&Stepping_Motor_New,&huart6);
				if(read_motor_position<= -Dis*0.1125){
					break;
			}
			//vTaskDelay(1);
		}
		
			}
		Motor_Position_Set_0_New(0);//清空了一次编码值
		vTaskDelay(100);
	
		}
	
}
void Motor_Runing_to(uint8_t dir_1 , uint8_t dir_2,  int32_t Dis, int32_t Dis_redu ,float Goal,  struct My_Motor_Param_New *Car_Param,struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,uint8_t pid_flag)
{
	if(pid_flag == use_pid){
		float cerrect_speed=0;
		int32_t temp_pulse = 0;
		
		Motor_Position_Set_0_New(0);//轮子电机角度清零
		vTaskDelay(100);
		if(dir_1==Go_Forward){
			
			Car_Param->Car_Direction_New = dir_1;
			Stepping_Motor_Wheel->Motor_Acceleration_New = 220;
			Car_Param->Car_Speed_y = 0;		
			/*陀螺仪PID调节过程*/
			
			my_motor_param_val_new.Speed_Correct_Value_New = 0;
			Clear_PID(1);
			while(1){
					if(add_speed_flag==0)
					{
						Car_Param->Car_Speed_x = 50;
					}
					else
					{
						Car_Param->Car_Speed_x = 240;//135
					}
					cerrect_speed=Get_Correct_Speed(Goal);
					Car_Param->Speed_Correct_Value_New = cerrect_speed;
					Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
				
	//			HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_9);//若一直在速度校正，则此小灯一直闪烁
				
				
				/*如果小车的第一个电机脉冲大于一个值（调试出来），则停车并跳出循环*/
				Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
				temp_pulse = Read_Motor_Real_Position_New(Stepping_Motor_Wheel,&huart6);//获取脉冲
				//temp_speed = Read_Motor_Real_Speed_New(Stepping_Motor_Wheel,&huart6);//获取速度
				//speed_now = temp_speed;
				if(temp_pulse >= (Dis-Dis_redu)*0.1125){
					Stepping_Motor_Wheel->Motor_Acceleration_New = 230;
					//Motor_Speed_Reduce(150,70);//开始减速，减速的加速度为100，减速的速度为70
	//				xTimerStart(Timer_acclerate,0);//开启定时器减速
	//				params.deceleration = 5;
	//				params.now_speed = temp_speed;
	//				params.target_speed = 70;
					
					//Car_Param->Car_Speed_x = params.now_speed;//设小基础速度
					Car_Param->Car_Speed_x = 80;
					//Car_Param->Speed_Correct_Value_New = cerrect_speed;
						Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
				}
				if(temp_pulse >= Dis*0.1125)
				{
					//xTimerStop(Timer_acclerate,0);	
					Stepping_Motor_Wheel->Motor_Acceleration_New = 245;
					Car_Param->Car_Speed_x = 0;
					//Car_Param->Speed_Correct_Value_New = 0;
					Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
					
					speed_correct.Kp = Gyro_Correct_Param_PID.Kp;
					speed_correct.Ki = Gyro_Correct_Param_PID.Ki;
					speed_correct.Kd = Gyro_Correct_Param_PID.Kd;
					Gyro_Correct_Param_PID.Kp = 0.4;
					Gyro_Correct_Param_PID.Ki = 0;
					Gyro_Correct_Param_PID.Kd = 5;//3
					while(1){
						Stepping_Motor_Wheel->Motor_Address_New = 0x01;
						temp_speed = Read_Motor_Real_Speed_New(Stepping_Motor_Wheel,&huart6);//获取速度
						cerrect_speed=Get_Correct_Speed(Goal);
						Car_Param->Speed_Correct_Value_New = cerrect_speed;
						Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
						if(temp_speed <= 30)
						{
							Car_Param->Car_Speed_x = 0;
							Car_Param->Speed_Correct_Value_New = 0 ;
							Stepping_Motor_Wheel->Motor_Acceleration_New = 225;
							Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
							break;
						}
					}
					//Motor_Stop();
					vTaskDelay(200);
					Motor_Stop();
					Gyro_Correct_Param_PID.Kp = speed_correct.Kp;
					Gyro_Correct_Param_PID.Ki = speed_correct.Ki;
					Gyro_Correct_Param_PID.Kd = speed_correct.Kd;
					break;
				}
				HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_SET);
				vTaskDelay(10);
			}
			Car_Param->Speed_Correct_Value_New = 0;
			Clear_PID(1);
			HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_RESET);
			/********************************/
			
			/*每一个节点都将电机的角度清零*/
			Motor_Position_Set_0_New(0);
			vTaskDelay(100);
			return ;
		}
		if(dir_1==Go_Behind)
		{
			
			Car_Param->Car_Direction_New = dir_1;
			Stepping_Motor_Wheel->Motor_Acceleration_New = 220;    
			Car_Param->Car_Speed_x = 240;//240
			Car_Param->Car_Speed_y = 0;		
			/*陀螺仪PID调节过程*/
			my_motor_param_val_new.Speed_Correct_Value_New = 0;
			Clear_PID(1);
			while(1){
				if(add_speed_flag==0)
				{
					Car_Param->Car_Speed_x = 50;
				}
				else
				{
					Car_Param->Car_Speed_x = 240;//135
				}
				cerrect_speed=Get_Correct_Speed(Goal);
				Car_Param->Speed_Correct_Value_New = cerrect_speed;
				Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
				
				/*如果小车的第一个电机脉冲大于一个值（调试出来），则停车并跳出循环*/
				Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
				temp_pulse = Read_Motor_Real_Position_New(Stepping_Motor_Wheel,&huart6);
				if(temp_pulse <= -(Dis-Dis_redu)*0.1125){
				//	Motor_Speed_Reduce(150,70);//开始减速，减速的加速度为100，减速的速度为70
					Stepping_Motor_Wheel->Motor_Acceleration_New = 200;
					Car_Param->Car_Speed_x = 50;//设小基础速度
					
					Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
				}
				if(temp_pulse <= -Dis*0.1125)
				{				
					Stepping_Motor_Wheel->Motor_Acceleration_New = 235;
					Car_Param->Car_Speed_x = 0;
					//Car_Param->Speed_Correct_Value_New = 0;
					Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
					
					speed_correct.Kp = Gyro_Correct_Param_PID.Kp;
					speed_correct.Ki = Gyro_Correct_Param_PID.Ki;
					speed_correct.Kd = Gyro_Correct_Param_PID.Kd;
					Gyro_Correct_Param_PID.Kp = 0.8;
					Gyro_Correct_Param_PID.Ki = 0;
					Gyro_Correct_Param_PID.Kd = 3;
					while(1){
						Stepping_Motor_Wheel->Motor_Address_New = 0x01;
						temp_speed = Read_Motor_Real_Speed_New(Stepping_Motor_Wheel,&huart6);//获取速度
						cerrect_speed=Get_Correct_Speed(Goal);
						Car_Param->Speed_Correct_Value_New = cerrect_speed;
						Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
						if(temp_speed <= 30)
						{
							Car_Param->Car_Speed_x = 0;
							Car_Param->Speed_Correct_Value_New = 0 ;
							Stepping_Motor_Wheel->Motor_Acceleration_New = 225;
							Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
							break;
						}
					}
					//Motor_Stop();
					vTaskDelay(200);
					Motor_Stop();
					Gyro_Correct_Param_PID.Kp = speed_correct.Kp;
					Gyro_Correct_Param_PID.Ki = speed_correct.Ki;
					Gyro_Correct_Param_PID.Kd = speed_correct.Kd;				
					break;
				}
				HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_SET);
				vTaskDelay(10);
			}
			Car_Param->Speed_Correct_Value_New = 0;
			Clear_PID(1);
			HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_RESET);
			/********************************/
			
			/*每一个节点都将电机的角度清零*/
			Motor_Position_Set_0_New(0);
			vTaskDelay(100);
			return ;
			
		}
		}
	else if(pid_flag == no_pid)
	{
		Stepping_Motor_New.Motor_Acceleration_New = 220;
		my_motor_param_val_new.Car_Speed_x = 220;
		my_motor_param_val_new.Car_Speed_y = 0;
		my_motor_param_val_new.Car_Direction_New = dir_1;
		Stepping_Motor_New.Motor_Position_New = Dis;
		Motor_Go_New(&my_motor_param_val_new,dir_2,Transmit_Speed_Pulse,1);
		/*捕获电机脉冲数*/
		vTaskDelay(5);
		Stepping_Motor_New.Motor_Address_New = 0x01;//第个轮子编码值
		
					if(dir_1 == Go_Forward){
				while(1){
					Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
					read_motor_position=Read_Motor_Real_Position_New(&Stepping_Motor_New,&huart6);
				if(read_motor_position>= Dis*0.1125){
					break;
				}
			}
			} else if(dir_1 == Go_Behind){
				while(1){
				Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
				read_motor_position=Read_Motor_Real_Position_New(&Stepping_Motor_New,&huart6);
				if(read_motor_position<= -Dis*0.1125){
					break;
			}
			//vTaskDelay(1);
		}
		
			}
		Motor_Position_Set_0_New(0);//清空了一次编码值
		vTaskDelay(100);
	
		}
	
}
//static void Timer_Func( TimerHandle_t xTimer )
//{
//	TimerParams_t *pParams = (TimerParams_t *)pvTimerGetTimerID(xTimer);
//	if (pParams != NULL) {
//        int acceleration = pParams->acceleration;
//        int deceleration = pParams->deceleration;
//        int *now_speed = &(pParams->now_speed);
//        int target_speed = pParams->target_speed;

//        // 如果当前速度小于目标速度，则加速
//        if (*now_speed < target_speed) {
//            // 计算新的速度，每次增加的步长为加速度
//            *now_speed += acceleration;
//            // 确保当前速度不超过目标速度
//            if (*now_speed > target_speed) {
//                *now_speed = target_speed;
//            }
//        }
//        // 如果当前速度大于目标速度，则减速
//        else if (*now_speed > target_speed) {
//            // 计算新的速度，每次减少的步长为减速度
//            *now_speed -= deceleration;
//            // 确保当前速度不低于目标速度
//            if (*now_speed < target_speed) {
//                *now_speed = target_speed;
//            }
//        }

//	
//	}
//}
//static void InputTask(void *params)
//{
//	QueueSetMemberHandle_t xQueueHandle;
//	
//	while (1)
//	{
//		/* 读队列集, 得到有数据的队列句柄 */
//		xQueueHandle = xQueueSelectFromSet(g_xQueueSetInput, portMAX_DELAY);
//		
//		if (xQueueHandle)
//		{
//			/* 读队列句柄得到数据,处理数据 */
//			if (xQueueHandle == G_xQueue_gyro)
//			{
//				ProcessIRData();//滑动平均滤波
//				vTaskDelay(1);
//			}
//			
//			
//		}
//	}
//	

//}
static void ProcessIRData(void)
{
	// 定义滑动平均滤波器的缓冲区
	static float Yaw_Buf[WINDOW_SIZE] = {0};
	static uint8_t index = 0;
	static float sum_yaw = 0;
	float Based_Yaw = 0;
	struct Gyro_Attitude g_attitude;
	xQueueReceive(g_xQueue_gyro, &g_attitude, portMAX_DELAY);
	// 更新滑动平均滤波器缓冲区
    sum_yaw -= Yaw_Buf[index]; // 减去即将被替换的数据
    Yaw_Buf[index] = g_attitude.yaw_set;
    sum_yaw += Yaw_Buf[index]; // 加上新的数据
    index = (index + 1) % WINDOW_SIZE; // 更新索引

    // 计算滑动平均值
    Based_Yaw = sum_yaw / WINDOW_SIZE;
	//xQueueSend(true_gyro,&Based_Yaw,0);
}

void follw_line(void)
{
	float exp_angle;
	float temp_value;

	Vision.target = exp_angle;
	Vision.measure = angle;
	
	temp_value = Position_PID(&Vision,&Vision_Param);
	
	
	
}

void correct_line(void)
{
	if(line_error > 0)
	{
		Motor_Turn_New(Turn_Left,Transmit_Speed_Pulse,10,OneCir_Pul*(line_error / 400.0f));
	}
	else if(line_error < -0)
	{
		Motor_Turn_New(Turn_Right,Transmit_Speed_Pulse,10,fabs(OneCir_Pul*(line_error / 400.0f)));
	}
}

void Motor_Runing_move_circle(uint8_t dir_1 , uint8_t dir_2,  int32_t Dis ,float Goal,  struct My_Motor_Param_New *Car_Param,struct Stepping_Motor_Param_New* Stepping_Motor_Wheel)
{
	float cerrect_speed=0;
	temp_pulse = 0;
	InitTypeDef_Param_PID pid_param;
	Motor_Position_Set_0_New(0);//轮子电机角度清零
	vTaskDelay(100);
	if(dir_1==Go_Forward){
		
		pid_param.Kp = Gyro_Correct_Param_PID.Kp;
		pid_param.Ki = Gyro_Correct_Param_PID.Ki;
		pid_param.Kd = Gyro_Correct_Param_PID.Kd;
		
		Gyro_Correct_Param_PID.Kp = 5.5;
		Gyro_Correct_Param_PID.Ki = 0;
		Gyro_Correct_Param_PID.Kd = 1.5;
		
	    Car_Param->Car_Direction_New = dir_1;
		Stepping_Motor_Wheel->Motor_Acceleration_New = 150;
		Car_Param->Car_Speed_y = 0;		
		/*陀螺仪PID调节过程*/
		
		my_motor_param_val_new.Speed_Correct_Value_New = 0;
		Clear_PID(1);
		Car_Param->Car_Speed_x = 50;
		while(1){
			  cerrect_speed=Get_Correct_Speed(Goal);
			  Car_Param->Speed_Correct_Value_New = cerrect_speed;
			  Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);		
			/*如果小车的第一个电机脉冲大于一个值（调试出来），则停车并跳出循环*/
			Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
			temp_pulse = Read_Motor_Real_Position_New(Stepping_Motor_Wheel,&huart6);//获取脉冲
			//temp_speed = Read_Motor_Real_Speed_New(Stepping_Motor_Wheel,&huart6);//获取速度
			if(temp_pulse >= Dis*0.1125){	
				Motor_Stop();
				//Car_Param->Car_Speed_x = 0;
				
				vTaskDelay(100);//这个延时是一定要加的，必须给这个函数反应时间
				break;
			}
			HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_SET);
			vTaskDelay(10);
		}
		Gyro_Correct_Param_PID.Kp = pid_param.Kp;
		Gyro_Correct_Param_PID.Ki = pid_param.Ki;
		Gyro_Correct_Param_PID.Kd = pid_param.Kd;
		
		Car_Param->Speed_Correct_Value_New = 0;
		Clear_PID(1);
		HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_RESET);
    /********************************/
		
		/*每一个节点都将电机的角度清零*/
		Motor_Position_Set_0_New(0);
		vTaskDelay(100);
		return ;
	}
	if(dir_1==Go_Behind)
	{
		Car_Param->Car_Direction_New = dir_1;
		Stepping_Motor_Wheel->Motor_Acceleration_New = 50;    
		Car_Param->Car_Speed_x = 75;
		Car_Param->Car_Speed_y = 0;		
		/*陀螺仪PID调节过程*/
		my_motor_param_val_new.Speed_Correct_Value_New = 0;
		Clear_PID(1);
		while(1){
		      cerrect_speed=Get_Correct_Speed(Goal);
			  Car_Param->Speed_Correct_Value_New = cerrect_speed;
			  Motor_Go_New(Car_Param,dir_2,Transmit_Speed,0);
//			HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_9);//若一直在速度校正，则此小灯一直闪烁
			/*如果小车的第一个电机脉冲大于一个值（调试出来），则停车并跳出循环*/
			Stepping_Motor_Wheel->Motor_Address_New = 0x01;//第二个轮子编码值
			temp_pulse = Read_Motor_Real_Position_New(Stepping_Motor_Wheel,&huart6);
			if(temp_pulse <= -Dis*0.1125){
				Motor_Stop();
				//Car_Param->Car_Speed_x = 0;
				vTaskDelay(100);//这个延时是一定要加的，必须给这个函数反应时间
					
				break;
			}
			HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_SET);
			vTaskDelay(10);
		}
		Car_Param->Speed_Correct_Value_New = 0;
		Clear_PID(1);
		HAL_GPIO_WritePin(GPIOD,GPIO_PIN_7,GPIO_PIN_RESET);
    /********************************/
		
		/*每一个节点都将电机的角度清零*/
		Motor_Position_Set_0_New(0);
		vTaskDelay(100);
		return ;
	}
}





//测试圆盘机抓取
//	goodom(1);//储存仓 一号仓
//	action(2);//转盘任务区
//	catch_the_object(1);//圆盘抓取模式
//	take_object_from();//完成把物块放入储存仓，转盘还在面向仓库
//	action(2);//转盘任务区
//	goodom(2);//仓库1
//	catch_the_object(1);//圆盘抓取模式
//	take_object_from();
//	action(2);//转盘任务区
//	goodom(3);//仓库1
//	catch_the_object(1);//圆盘抓取模式
//	take_object_from();
//	action(2);//转盘任务区
//	goodom(1);//仓库1


//测试圆盘机抓取

//	catch_(4);//侦察,打开一点不然会碰到
//	action(2);//转盘任务区
//	Find_mode_Com(3);//物料定位//2
//	vTaskDelay(300);
//	beer_on();
//	the_center_x = x_y_center[7][0];
//	the_center_y = x_y_center[7][1];	
//	positioning(2);
//	
//	goodom(1);//储存仓 一号仓
//	Find_mode_Com(1);//颜色识别
//	//vTaskDelay(300);
//	/*避免用来定位的物料的颜色与第一个要抓取颜色一样，然后直接抓取的情况*/
//	true_color = 0;
//	last_true_color = true_color;
//	while(last_true_color == true_color)
//	{
//		vTaskDelay(2);
//	}
//	/****************/
//	while(true_color !=Grab_Order[0])//第一个物块
//	{
//		vTaskDelay(2);
//	}
//	//vTaskDelay(800);
//	Find_mode_Com(4);//关闭识别模式
//	/*-------------------调整完毕后第一个目标------------------------------------*/
//	catch_object_from_store(1);
//	put_out_object(3);//到物料盘上的高度要改/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//	
//	/*-------------------调整完毕后第二个目标------------------------------------*/
//	catch_(4);//侦察,打开一点不然会碰到
//	goodom(2);//储存仓 二号仓
//	true_color = 0;
//	vTaskDelay(2500);
//	Find_mode_Com(1);
//	while(true_color !=Grab_Order[1])//第一个物块
//	{
//		vTaskDelay(2);
//	}
//	//vTaskDelay(800);
//	Find_mode_Com(4);//关闭识别模式
//	catch_object_from_store(2);
//	put_out_object(3);//到物料盘上的高度要改/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//	/*-------------------调整完毕后第三个目标------------------------------------*/
//	catch_(4);//侦察,打开一点不然会碰到
//	goodom(3);//储存仓 二号仓
//	true_color = 0;
//	vTaskDelay(2500);
//	Find_mode_Com(1);
//	while(true_color !=Grab_Order[2])//第一个物块
//	{
//		vTaskDelay(2);
//	}
//	//vTaskDelay(800);
//	Find_mode_Com(4);//关闭识别模式
//	catch_object_from_store(3);
//	put_out_object(3);//到物料盘上的高度要改/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//	
//	
//	action(2);//转盘任务区
//	goodom(1);//仓库1
//	/**********抓完之后向左走一小段**********/
//	Stepping_Motor_New.Motor_Acceleration_New = Left_Acc;
//	my_motor_param_val_new.Car_Speed_x = 0;
//	my_motor_param_val_new.Car_Speed_y = Left_Speed;
//	my_motor_param_val_new.Car_Direction_New = Go_Left;
//	Stepping_Motor_New.Motor_Position_New = OneCir_Pul*0.25;
//	Motor_Go_New(&my_motor_param_val_new,Go_Left_Right,Transmit_Speed_Pulse,1);
//	vTaskDelay(650);
//		/********************************/
//	Motor_Position_Set_0_New(0);
//	vTaskDelay(100);
//	//temp_base_yaw = Get_Based_Yaw();//重新看一次？
//	
//	
//	vTaskDelay(100);






