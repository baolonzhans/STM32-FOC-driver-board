#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

void key_Init(void);          // 初始化所有按键（PA0, PB0, PB2）
uint8_t key_Scan_GPIO(uint8_t gpio_index);  // 直接读取电平（0=按下，1=释放）

// 为了兼容旧代码，保留原有函数声明
uint8_t key_OT0(void);
uint8_t key_OT1(void);
uint8_t key_OT2(void);

#endif