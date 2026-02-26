#ifndef _STEP_MOTOR_TASK_H
#define _STEP_MOTOR_TASK_H
#include "stm32f7xx_hal.h"
#include "start_task.h"
#include "motor_control_new.h"
#include "gyro_task.h"
#include "grab_put_task.h"
#include "elec_switch_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "timers.h"
#include "semphr.h"
#include "cmsis_os.h"
#include "stm32f7xx_it.h"
#define Go_Forward 1
#define Go_Behind  0
#define Go_Left    0
#define Go_Right   1
#define Go_Left_Behind 0
#define Go_Left_Forward 1

#define TRUE_GYRO_SIZE 5
#define WINDOW_SIZE 10  //滑动平均滤波的缓存大小
#define local_down  360*2.5

#define use_pid 1
#define no_pid 0

// 定时器参数结构体
typedef struct {
    int acceleration;
    int deceleration;
	int now_speed;
	int target_speed;
} TimerParams_t;
extern uint32_t speed_now;
extern float temp_base_yaw;
void Step_Motor_Task(void *pvParameters);
static void InputTask(void *params);
static void ProcessIRData(void);
	
int32_t Select_Position(uint8_t Color,uint8_t Area);
void Recieve_object(void);
void beer_on(void);
void Motor_Speed_Reduce(uint16_t R_Acc,uint16_t R_Speed);
void left_go(int32_t dis);
void right_go(int32_t dis) ;
void turn90(void);
void Motor_Runing(uint8_t dir_1 , uint8_t dir_2,  int32_t Dis, int32_t Dis_redu ,float Goal,struct My_Motor_Param_New *Car_Param,struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,uint8_t pid_flag);
void Motor_Runing_move_circle(uint8_t dir_1 , uint8_t dir_2,  int32_t Dis,float Goal,  struct My_Motor_Param_New *Car_Param,struct Stepping_Motor_Param_New* Stepping_Motor_Wheel);
void Motor_Runing_to(uint8_t dir_1 , uint8_t dir_2,  int32_t Dis, int32_t Dis_redu ,float Goal,  struct My_Motor_Param_New *Car_Param,struct Stepping_Motor_Param_New* Stepping_Motor_Wheel,uint8_t pid_flag);
extern int32_t Distance_x[9];
extern int go_right_flag;
extern int go_left_flag;
void correct_line(void);
static void Timer_Func( TimerHandle_t xTimer );
#endif
