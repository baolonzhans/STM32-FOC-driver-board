#include "stm32f10x.h"
#include "Delay.h"

// 按键引脚映射
// 0: PA0, 1: PB0, 2: PB2
#define KEY0_PIN   GPIO_Pin_0
#define KEY0_PORT  GPIOA
#define KEY0_CLK   RCC_APB2Periph_GPIOA

#define KEY1_PIN   GPIO_Pin_0
#define KEY1_PORT  GPIOB
#define KEY1_CLK   RCC_APB2Periph_GPIOB

#define KEY2_PIN   GPIO_Pin_2
#define KEY2_PORT  GPIOB
#define KEY2_CLK   RCC_APB2Periph_GPIOB

// 初始化所有按键（PA0, PB0, PB2）为上拉输入
void key_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    // 使能 GPIOA 和 GPIOB 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    // PA0 上拉输入
    GPIO_InitStructure.GPIO_Pin = KEY0_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;   // 上拉输入
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY0_PORT, &GPIO_InitStructure);

    // PB0 上拉输入
    GPIO_InitStructure.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    // PB2 上拉输入
    GPIO_InitStructure.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);
}

// 直接读取指定按键的电平（不带消抖）
// gpio_index: 0->PA0, 1->PB0, 2->PB2
// 返回值: 0=按下（低电平）, 1=释放（高电平）
uint8_t key_Scan_GPIO(uint8_t gpio_index)
{
    switch(gpio_index)
    {
        case 0:
            return GPIO_ReadInputDataBit(KEY0_PORT, KEY0_PIN);
        case 1:
            return GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN);
        case 2:
            return GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN);
        default:
            return 1;   // 无效索引，返回释放状态
    }
}

// ---------- 以下为原有代码（PA1, PA3, PA5 带消抖和等待释放）----------
// 保留原样，未作改动
uint8_t key_OT0(void) { /* ... 原有代码 ... */ }
uint8_t key_OT1(void) { /* ... 原有代码 ... */ }
uint8_t key_OT2(void) { /* ... 原有代码 ... */ }