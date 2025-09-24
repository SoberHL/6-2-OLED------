#include "main.h"

/************************
一些必要的说明或数据:

在目前的程序设计中,满速运转时电机编码器大致显示为250
************************/

#define ANGLE Roll		//小车的平衡用的是翻滚角
//#define DEBUG				//调试状态，会禁用对电机的调控

/*速度及转向的变量*/
int16_t L_Encoder,R_Encoder;				//左轮右轮速度
int16_t ax,ay,az,gx,gy,gz;					//加速度，陀螺仪角速度
float Pitch,Roll,Yaw;								//俯仰角默认跟中值一样，翻滚角，偏航角
float Desire_Turn;									//期望转角

/*串口模块变量*/
Receive_Flag_Indicator Receive_Flag = nodata;

/*杂项变量*/
uint8_t Kf = 1;											//电机运行标志位

float Kp = 0.5;
float Num2;

//测距模块
uint32_t Distance_Thershold;

//从Flash中读取存储的参数
void Data_Update(void)
{
	Balance_PID.Kp = u32_to_float(Store_Data[1]);
	Balance_PID.Ki = u32_to_float(Store_Data[2]);
	Balance_PID.Kd = u32_to_float(Store_Data[3]);
	Speed_PID.Kp = u32_to_float(Store_Data[4]);
	Speed_PID.Ki = u32_to_float(Store_Data[5]);
	Speed_PID.Kd = u32_to_float(Store_Data[6]);
	Speed_PID.Target = u32_to_float(Store_Data[7]);
	Kf = Store_Data[8];
	Balance_PID.Target = u32_to_float(Store_Data[9]);
	Distance_Thershold = Store_Data[10];
}

//开屏欢迎界面
void Welcome(void)
{
	OLED_ShowString(0,0 ,"  欢迎使用      ",OLED_8X16);
	OLED_ShowString(0,16,"平衡车控制系统  ",OLED_8X16);
	OLED_ShowString(0,48,"2025.9.11   V6.2",OLED_8X16);
	OLED_Update();
	for(uint8_t i = 0; i < 12; i++)
	{
    OLED_ShowString(32, 32, "Loading", OLED_8X16);
		if(i % 6 == 0){OLED_ShowString(88,32,"     ", OLED_8X16);}
		if(i % 6 == 1){OLED_ShowString(88,32,".    ", OLED_8X16);}
		if(i % 6 == 2){OLED_ShowString(88,32,"..   ", OLED_8X16);}
		if(i % 6 == 3){OLED_ShowString(88,32,"...  ", OLED_8X16);}
		if(i % 6 == 4){OLED_ShowString(88,32,".... ", OLED_8X16);}
		if(i % 6 == 5){OLED_ShowString(88,32,".....", OLED_8X16);}
		
    OLED_Update();
    Delay_ms(100);
	}
	
	OLED_Clear();
}

int main(void)
{
	NVIC_GroupInit();
	OLED_Init();
	ReadFromFlash();	//从Flash中获取数据，更新缓存数组Store_Data
	Data_Update();		//把数组中的数据更新为PID参数
	Welcome();

	Key_Init();
	Store_Init();
	Encoder1_Init();
	Encoder2_Init();
	Serial3_Init();
	LED_Init();
	HCSR_04_Init();
	MPU6050_Init();
	MPU6050_DMP_Init();
	
	Motor_Init();			//其中用到了TIM1产生中断,最后初始化
		
	while(1)
	{
		menu1();
	}
}

void TIM1_UP_IRQHandler(void)
{
	static uint16_t count1 = 0;
	static uint16_t count2 = 0;
	static uint16_t count3 = 0;
	static uint16_t count4 = 0;
	if(TIM_GetITStatus(TIM1,TIM_IT_Update)==SET)//0.1ms进一次
	{
		/*角度环作为内环，速度环为外环*/
		count1++;count2++;count3++;count4++;
		if(count1 >= 30)
		{
			count1=0;
			
			/*角度读取*/
			MPU6050_DMP_Get_Data(&Pitch,&Roll,&Yaw);				//读取姿态信息(其中偏航角有飘移是正常现象)
			MPU_Get_Gyroscope(&gx,&gy,&gz);

			/*1.获取实际值*/
			Balance_PID.Actual = ANGLE;
			Turn_PID.Actual = gz;
			
			if(ANGLE > 30 || ANGLE < -30)//角度过大关闭电机
			{
				Kf = 0;
				LED_Control(ON);
			}
			
			else {LED_Control(OFF);}
			
			/*2-4*/
			Vertical_Loop(gx,&Balance_PID);//直立环PID调控
			Turn_Loop(&Turn_PID);					 //转向环PID调控
			
			/*5.执行控制*/
			int16_t PWM_Out = Balance_PID.Out + Speed_PID.Out;
			
			#ifndef DEBUG
				Motor1_SetPWM(Kf * (PWM_Out + Turn_PID.Out));
				Motor2_SetPWM(Kf * (PWM_Out - Turn_PID.Out));
			#endif
						
		}
		
		if(count2 >= 200)
		{
			count2 = 0;
			
			/*1.获取实际值*/
			L_Encoder = Encoder1_Get();
			R_Encoder = Encoder2_Get();
			Speed_PID.Actual = (L_Encoder + R_Encoder) / 2;
			
			/*2-4*/
			Speed_Loop(&Speed_PID);//速度环PID调控
			
		}
		
		if(count3 >= 600)
		{
			count3 = 0;
			HCSR04_Start();			
		}
		
		if(count4 >= 10)
		{
			count4 = 0;
			Key_Tick();
		}
		
		TIM_ClearITPendingBit(TIM1,TIM_IT_Update);
	}
}

void USART3_IRQHandler(void)
{
	static volatile RxState_Indicator RxState=Starting;
	
	/*如果收到了数据*/
	if(USART_GetITStatus(USART3,USART_IT_RXNE)==SET)
	{
		
		uint8_t RxData=USART_ReceiveData(USART3);//读取DR中的数据
		
		/*根据不同的状态指示值执行不同的操作*/
		if(RxState==Starting)//等待包头的状态
		{
			if(RxData=='@')
			{
				RxState=Head_Received;//收到包头改变状态为接收中
			}
			
			else //发送的不是包头
			{
				Serial_SendString("Error Head!\r\n");
			}
		}
		
		else if(RxState==Head_Received)//数据接收中的状态
		{
			if(RxData=='F')//收到第一个包尾
			{
				RxState=Ending;//改变状态为结束
			}
			
			else if(RxData == '1')
			{
				Speed_PID.Target = 30;		//收到有效数据后的操作
			}
			else if(RxData == '2')
			{
				Speed_PID.Target = 60;
			}
			else if(RxData == '3')
			{
				Speed_PID.Target = -30;
			}
			else if(RxData == '4')
			{
				Speed_PID.Target = 0;
			}
			else if(RxData == '5')
			{
				Turn(30);
			}
			else if(RxData == '6')
			{
				Turn(-30);
			}
			else if(RxData == '7')
			{
				Kf = 0;
			}
			
		}

		else if(RxState==Ending)//等待包尾状态
		{
			if(RxData=='E')//收到第二个包尾
			{
				RxState=Starting;//改变状态为开始接收
				Serial_SendString("State reset to Starting");
				Receive_Flag=received;//收到标志位置1
			}
			
			else //发送的不是有效命令或包尾
			{
				Serial_SendString("Error Second Tail!");
			}			

		}
		USART_ClearITPendingBit(USART3,USART_IT_RXNE);//读取RD也可达到清标志位的目的
	}
}

