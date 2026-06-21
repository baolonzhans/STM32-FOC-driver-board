#include"stm32f10x.h"
void LCD_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
    GPIO_InitTypeDef GPIO_Iintstructure;
    GPIO_Iintstructure.GPIO_Mode=GPIO_Mode_Out_PP;
    GPIO_Iintstructure.GPIO_Pin=GPIO_Pin_0;
    GPIO_Iintstructure.GPIO_Speed=GPIO_Speed_50MHz;

    GPIO_Init(GPIOA,&GPIO_Iintstructure);
  

}
void LCD_OFF(void)
{
    GPIO_ResetBits(GPIOA,GPIO_Pin_0);

}
void LCD_ON(void)
{
    GPIO_SetBits(GPIOA,GPIO_Pin_0);
}
