#ifndef __KEY_H__
#define __KEY_H__

//按键掩码宏定义
#define KEY_HOLD 			0x01
#define KEY_DOWN 			0x02
#define KEY_UP   			0x04
#define KEY_SINGLE   	0x08
#define KEY_DOUBLE   	0x10
#define KEY_LONG   		0x20
#define KEY_REPEAT   	0x40

//按键数量
#define KEY_AMOUNT 3

//按键引脚配置
#define KEY_12_GPIO GPIOC
#define KEY_3_GPIO GPIOB
#define KEY2_PIN GPIO_Pin_14
#define KEY1_PIN GPIO_Pin_15
#define KEY3_PIN GPIO_Pin_1
//#define KEY4_PIN GPIO_Pin_14

//按键状态宏定义
#define KEY_PRESSED   1
#define KEY_UNPRESSED 0

//按键相关时间阈值设置
#define KEY_DOUBLE_THREHOLD 0
#define KEY_LONG_THREHOLD 	500
#define KEY_TIME_REPEAT 		60

void Key_Init(void);
uint8_t Key_Check(uint8_t n,uint8_t Flag);
void Key_Tick(void);

#endif
