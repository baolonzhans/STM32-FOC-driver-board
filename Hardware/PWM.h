#ifndef __PWM_H
#define __PWM_H

#include <stdint.h>

void PWM_Init(void);                 // 初始化 TIM2 通道2/3/4，PA1/PA2/PA3，10kHz
void PWM_SetDuty(uint8_t channel, uint8_t percent);  // channel:1~3, percent:0~100
uint8_t PWM_GetDuty(uint8_t channel);

#endif