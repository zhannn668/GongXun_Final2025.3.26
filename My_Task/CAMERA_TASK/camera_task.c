#include "camera_task.h"
#include "step_motor_task.h"
#include "stdio.h"
#include "RQ_code.h"
#include "jetson_nano.h"
#include "pid.h"
#include <stdio.h>
#include <math.h>
#include <time.h>
#define Left_Acc 80
int32_t temp_pulse_ceshi = 0;
uint8_t num = 1;
int32_t Dis_ceshi = 0;
int32_t Dis_redu_ceshi = 0;
float temp_base_yaw_ceshi = 0;
int32_t Distance_x_ceshi[2]={OneCir_Pul*2.8,OneCir_Pul*6.5};
int32_t Dis_Redution_ceshi[2]={OneCir_Pul*1,OneCir_Pul*2};

int32_t current_time=0;
InitTypeDef_Param_PID Correct_Param_PID = {0};
InitTypeDef_Incremental_PID Correct_Incremental_PID = {0};

float output;
void Camera_Task(void *pvParameters)
{
  action(2);//转盘任务区
  catch_(4);//侦察,打开一点不然会碰到
  Find_mode_Com(2);
  positioning(1);
  beer_on();
//  Grab_Task();
  vTaskDelay(5000);
	
}
