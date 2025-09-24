#include "stm32f10x.h"       // Device header
#include "Delay.h"
#include "Key.h"

int8_t Key_Flag[KEY_AMOUNT];

//初始化B1，B11端口
void Key_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_IPU;//按键按下为低电平,选上拉输入
	GPIO_InitStructure.GPIO_Pin=KEY1_PIN | KEY2_PIN;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(KEY_12_GPIO,&GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_IPU;//按键按下为低电平,选上拉输入
	GPIO_InitStructure.GPIO_Pin=KEY3_PIN;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_Init(KEY_3_GPIO,&GPIO_InitStructure);
}

//用于检测对应按键状态
uint8_t Key_GetState(uint8_t n)
{
	if(n == 1)
	{
		if(GPIO_ReadInputDataBit(KEY_12_GPIO,KEY1_PIN) == 0)
		{
			return KEY_PRESSED;
		}
	}
	else if(n == 2)
	{
		if(GPIO_ReadInputDataBit(KEY_12_GPIO,KEY2_PIN) == 0)
		{
			return KEY_PRESSED;
		}
	}
	else if(n == 3)
	{
		if(GPIO_ReadInputDataBit(KEY_3_GPIO,KEY3_PIN) == 0)
		{
			return KEY_PRESSED;
		}
	}
	
	return KEY_UNPRESSED;
}

//检查对应按键的对应位是否为零
uint8_t Key_Check(uint8_t n,uint8_t Flag)
{
	if(Key_Flag[n-1] & Flag)
	{
		if(Flag != KEY_HOLD)//KEY_HOLD在中断内清零,需要排除
		{
			Key_Flag[n-1] &= ~Flag;	//检查对应位后清零
		}
		return 1;
	}
	else return 0;
}

void Key_Tick(void)
{
	static uint8_t count,i;    						 													//计数器分频,遍历变量
	static uint8_t Curr_State[KEY_AMOUNT],Prev_State[KEY_AMOUNT];		//本次状态和上次状态
	static uint8_t S[KEY_AMOUNT];										 								//按键状态变量
	static uint16_t Time[KEY_AMOUNT];								 								//按键时间
	
	count ++;
	
	for(i = 0;i < KEY_AMOUNT;i ++)//对4个按键进行遍历
	{
		if(Time[i] > 0)//时间自减
		{
			Time[i] --;
		}
	}
	
	
	if(count>=20)
	{
		count = 0;
		
		for(i = 0;i < KEY_AMOUNT;i ++)//对4个按键进行遍历
		{
			Prev_State[i] = Curr_State[i];
			Curr_State[i] = Key_GetState(i + 1);
			//获取本次和上次按键状态
			
			//检测是否按下
			if(Curr_State[i] == KEY_PRESSED)
			{
				//HOLD = 1;
				Key_Flag[i] |= KEY_HOLD;
			}
			else
			{
				//HOLD = 0;
				Key_Flag[i] &= ~KEY_HOLD;
			}
			
			//按下瞬间的判断
			if(Curr_State[i] == KEY_PRESSED && Prev_State[i] == KEY_UNPRESSED)
			{
				//DOWN = 1;
				Key_Flag[i] |= KEY_DOWN;
			}
			
			//松开瞬间的判断
			if(Curr_State[i] == KEY_UNPRESSED && Prev_State[i] == KEY_PRESSED)
			{
				//UP = 1;
				Key_Flag[i] |= KEY_UP;
			}
			
			//按键状态处理
			switch (S[i])
			{
				case 0://按键空闲
				{
					if(Curr_State[i] == KEY_PRESSED)
					{
						Time[i] = KEY_LONG_THREHOLD;	//设定长按时间阈值
						S[i] = 1;											//状态设置为1
					}
					break;
				}
				case 1://按键处于按下状态
				{
					if(Curr_State[i] == KEY_UNPRESSED && Time[i] > 0)	//捕捉按键松开,且未达到长按时间阈值,判断为短按
					{
						Time[i] = KEY_DOUBLE_THREHOLD;									//设定双击时间阈值
						S[i] = 2;																				//状态设置为2
					}						
					else if(Time[i] == 0)															//长按等待时间耗尽,判定为长按
					{						
						Time[i] = KEY_TIME_REPEAT;											//设定按键重复时间
						Key_Flag[i] |= KEY_LONG;												//设定Key_Flag的长按标志位
						S[i] = 4;																				//状态设置为4
					}
					break;
				}
				case 2://按键处于松开状态
				{
					if(Curr_State[i] == KEY_PRESSED && Time[i] > 0)		//捕捉按键在双击时间阈值内被按下,判定为双击
					{
						Key_Flag[i] |= KEY_DOUBLE;											//设定Key_Flag的双击标志位
						S[i] = 3;																				//状态设置为3
					}
					else if (Time[i] == 0)														//双击等待时间耗尽,判定为单击
					{
						Key_Flag[i] |= KEY_SINGLE;											//设定Key_Flag的单击标志位
						S[i] = 0;																				//状态设置为0
					}
					break;
				}
				case 3://按键已经被双击但未松手
				{
					if(Curr_State[i] == KEY_UNPRESSED)								//捕捉按键松开
					{
						S[i] = 0;																				//状态设置为0
					}
					break;
				}
				case 4://按键已被长按但未松手
				{
					if(Curr_State[i] == KEY_UNPRESSED)								//捕捉按键松开
					{	
						S[i] = 0;																				//状态设置为0
					}
					else if(Time[i] == 0)															//长按时间耗尽
					{
						Time[i] = KEY_TIME_REPEAT;											//再次设定重复时间
						Key_Flag[i] |= KEY_REPEAT;											//设定Key_Flag的重复标志位
					}
					break;
				}
			}
		}
	}
}
