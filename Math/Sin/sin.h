#ifndef __SIN_H__
#define __SIN_H__
#define PI 3.1415926

struct sin_param
{
	int time;   //时间
	float angle;  //角度
	float angle_velocity;  //角速度
	float ampliyude;     //振幅
};

float sin_wave(struct sin_param* param);
#endif
