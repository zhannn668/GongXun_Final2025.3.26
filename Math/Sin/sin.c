#include "sin.h"
#include "math.h"

extern struct sin_param sin_task;

float sin_wave(struct sin_param* param)
{
	float output = 0;
	
	param->angle = param->time * param->angle_velocity;
	
	output = param->ampliyude * sin(param->angle * PI / 180);
	
	param->time++;
	
	if(param->time >= 720)
		param->time = 0;
	
	return output;
}
