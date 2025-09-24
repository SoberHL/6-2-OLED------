#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "Timer.h"

uint32_t Distance;
uint16_t count;

void HCSR_04_Init(void)
{
	Timer_Init();
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);//开启外设时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;//创建结构体存放参数
	
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_Out_PP;//输出
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;

	GPIO_Init(GPIOA,&GPIO_InitStructure);//初始化GPIO
	
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_IN_FLOATING;//输入
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_2;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	
	GPIO_Init(GPIOA,&GPIO_InitStructure);//初始化GPIO

	GPIO_EXTILineConfig(GPIO_PortSourceGPIOA,GPIO_PinSource2);//配置AFIO选择哪个GPIOPin中断引脚
	
	/*EXTI初始化*/
	EXTI_InitTypeDef EXTI_InitStructure;
	EXTI_InitStructure.EXTI_Line=EXTI_Line2;
	EXTI_InitStructure.EXTI_LineCmd=ENABLE;
	EXTI_InitStructure.EXTI_Mode=EXTI_Mode_Interrupt;
	EXTI_InitStructure.EXTI_Trigger=EXTI_Trigger_Rising_Falling;
	EXTI_Init(&EXTI_InitStructure);
	
	/*NVIC初始化*/
	NVIC_InitTypeDef NVIC_InitStruct;
	
	NVIC_InitStruct.NVIC_IRQChannel=EXTI2_IRQn;
	NVIC_InitStruct.NVIC_IRQChannelCmd=ENABLE;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority=0;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority=0;
	NVIC_Init(&NVIC_InitStruct);
	
	NVIC_InitStruct.NVIC_IRQChannel=TIM3_IRQn;
	NVIC_InitStruct.NVIC_IRQChannelCmd=ENABLE;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority=1;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority=1;
	NVIC_Init(&NVIC_InitStruct);
}

void HCSR04_Start(void)
{
	GPIO_WriteBit(GPIOA,GPIO_Pin_3,Bit_SET);
	Delay_us(15);
	GPIO_WriteBit(GPIOA,GPIO_Pin_3,Bit_RESET);
}

//中断函数
void EXTI2_IRQHandler(void)
{
	if(EXTI_GetITStatus(EXTI_Line2)==SET)
	{
		if(GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_2)==1)
		{
			TIM_Cmd(TIM3,ENABLE);//时钟使能
		}
		if(GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_2)==0)
		{
			Distance=((count*1000+TIM_GetCounter(TIM3))/58);
			TIM_Cmd(TIM3,DISABLE);//关闭时钟
			count=0;TIM3->CNT=0;	//清空计数器
		}
		EXTI_ClearITPendingBit(EXTI_Line2);//手动置低标志位
	}
}

void TIM3_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM3,TIM_IT_Update)!=RESET)
	{
		count++;
		TIM_ClearITPendingBit(TIM3,TIM_IT_Update);
	}
}
