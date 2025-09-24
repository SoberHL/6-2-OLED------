#ifndef __LED_H__
#define __LED_H__

typedef enum{ON,OFF} LED_BitAction;
void LED_Init(void);
void LED_Control(unsigned char i);
void LED_Convert(void);

#endif
