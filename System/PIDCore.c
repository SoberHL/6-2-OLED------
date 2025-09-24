#include "stm32f10x.h"                  // Device header
#include "Encoder.h"
#include "Motor.h"
#include "LED.h"
#include "PIDCore.h"
#include <math.h>

#define EPSLION 0.001
#define ZERO 4.75			//机械中值

extern float Yaw;
extern PID_t Turn_PID;

PID_t Turn_PID = {
	.Kp = 0,		 //Kp为正表示顺时针转,无需手动更改
	.Ki = 0,
	.Kd = 0.02,
	.Target = 0,
	
	.OutMax = 50,
	.OutMin = -50,
};

PID_t Speed_PID = {
	.Kp = 1.4,
	.Ki = 1.4 / 200,
	.Kd = 0,
	.Target = 0,
	
	.OutMax = 100,
	.OutMin = -100,
};

PID_t Balance_PID = {
	.Kp = 10 * 0.6,
	.Ki = 0,
	.Kd = -0.055 * 0.6 ,		//此处包含了微分先行的思想，是直接对实际值求微分
	.Target = ZERO,
	
	.OutMax = 100,
	.OutMin = -100,
};

PID_t Balance_PID_BKP = {
	.Kp = 10 * 0.6,
	.Ki = 0,
	.Kd = -0.055 * 0.6 ,		//此处包含了微分先行的思想，是直接对实际值求微分
	.Target = ZERO,
	
	.OutMax = 100,
	.OutMin = -100,
};

PID_t Turn_PID_BKP = {
	.Kp = 0,		 //Kp为正表示顺时针转,无需手动更改
	.Ki = 0,
	.Kd = 0.02,
	.Target = 0,
	
	.OutMax = 50,
	.OutMin = -50,
};

PID_t Speed_PID_BKP = {
	.Kp = 1.4,
	.Ki = 1.4 / 200,
	.Kd = 0,
	.Target = 0,
	
	.OutMax = 100,
	.OutMin = -100,
};

//直立环
void Vertical_Loop(float Gyro,PID_t *p)
{
	p->Error0 = p->Target - p->Actual;
		
	p->Out = p->Kp * p->Error0 + p->Kd * Gyro;
	
	if(p->Out > p->OutMax ){p->Out = p->OutMax ;}
	if(p->Out < p->OutMin ){p->Out = p->OutMin ;}
}

//速度环
void Speed_Loop(PID_t *p)
{
	static int16_t Encoder_Least,Encoder,Encoder_Int;
	static float ErrorMax = 0;
	
	float alpha = 0.6;	//滤波系数，越大滤波效果越强
	Encoder_Least = p->Actual;

	Encoder = (1-alpha) * Encoder_Least + alpha * Encoder; //一阶低通均值滤波
	
	Encoder_Int += Encoder;
	p->Error0 = Encoder - p->Target;
	
	if(p->Error0 > ErrorMax){ErrorMax = p->Error0;}
	
	if(fabs(p->Error0) <= 1)//误差过小时置零速度环(输入死区)
	{
		p->Out = 0;
	}
	else 
	{
		p->Out = p->Kp * p->Error0 + p->Ki * Encoder_Int;
	}
	
	/*4.输出限幅和积分限幅*//*注意Out的范围*/
	if(Encoder_Int >  70){Encoder_Int =  70;}
	if(Encoder_Int < -70){Encoder_Int = -70;}
	
	if(p->Out > p->OutMax ){p->Out = p->OutMax ;}
	if(p->Out < p->OutMin ){p->Out = p->OutMin ;}
}

//转向环
void Turn_Loop(PID_t *p)
{
	if(fabs(p->Target) < EPSLION)//无转向需求
	{
		p->Out = p->Kd * p->Actual;
	}
	else 
	{
		p->Out = p->Kp * 10;	 //默认旋转速度为10
		if(fabs(Yaw - p->Target) < 2)	//允许的误差范围是正负2度
		{
			p->Target = 0.0f;
		}
	}
}

//处理后再传入p->Target
float add_180_range(float a, float b) 
{
    // 计算原始和
    float sum = a + b;
    
    // 调整到-180到+180范围内
    sum = fmodf(sum, 360.0f);  // 先模360
    
    // 处理结果在(180,360)的情况
    if (sum > 180.0f) 
		{
			sum -= 360.0f;
    }
    // 处理结果在[-360,-180)的情况
    else if (sum <= -180.0f) 
		{
			sum += 360.0f;
    }
    
    return sum;
}

void Turn(float Turn_Angle)//顺时针为负
{
	if(Turn_Angle < 0)
	{
		Turn_PID.Kp = 1;
	}
	else
	{
		Turn_PID.Kp = -1;
	}
	Turn_PID.Target = (add_180_range(Yaw,Turn_Angle));
}
