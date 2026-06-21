#include "stm32f10x.h"
#include "PWM.h"

void PWM_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // ÆµÂÊ 20kHz
    TIM_TimeBaseStructure.TIM_Period = 99;
    TIM_TimeBaseStructure.TIM_Prescaler = 35;            // 72MHz/(35+1)=2MHz, 2MHz/(99+1)=20kHz
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 10;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM_OC2Init(TIM2, &TIM_OCInitStructure);
    TIM_OC3Init(TIM2, &TIM_OCInitStructure);
    TIM_OC4Init(TIM2, &TIM_OCInitStructure);

    TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM2, ENABLE);

    TIM_Cmd(TIM2, ENABLE);
}

void PWM_SetDuty(uint8_t channel, uint8_t percent)
{
    uint16_t ccr = percent;
    if (ccr > 100) ccr = 100;
    switch(channel)
    {
        case 1: TIM_SetCompare2(TIM2, ccr); break;
        case 2: TIM_SetCompare3(TIM2, ccr); break;
        case 3: TIM_SetCompare4(TIM2, ccr); break;
        default: break;
    }
}

uint8_t PWM_GetDuty(uint8_t channel)
{
    uint16_t ccr;
    switch(channel)
    {
        case 1: ccr = TIM_GetCapture2(TIM2); break;
        case 2: ccr = TIM_GetCapture3(TIM2); break;
        case 3: ccr = TIM_GetCapture4(TIM2); break;
        default: ccr = 0;
    }
    if (ccr > 100) ccr = 100;
    return (uint8_t)ccr;
}