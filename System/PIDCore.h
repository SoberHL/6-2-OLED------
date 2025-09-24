#pragma once		//防重复包含

typedef struct {
	float Target;
	float Actual;
	float Out;
	
	float Kp;
	float Ki;
	float Kd;
	
	float Error0;
	float Error1;
	float ErrorInt;
	
	float OutMax;
	float OutMin;
}PID_t;

extern PID_t Turn_PID		 ,Balance_PID		 ,Speed_PID;
extern PID_t Turn_PID_BKP,Balance_PID_BKP,Speed_PID_BKP;
void Vertical_Loop(float Gyro,PID_t *p);
void Speed_Loop(PID_t *p);
void Turn_Loop(PID_t *p);
float add_180_range(float a, float b);
void Turn(float Turn_Angle);//顺时针为负
