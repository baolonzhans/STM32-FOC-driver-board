#include "oled.h"
#include "oledfont.h"
#include "Delay.h"

// 硬件 I2C 初始化 (PB6 SCL, PB7 SDA, 300kHz)
static void I2C_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    I2C_InitTypeDef I2C_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;   // 复用开漏
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    I2C_DeInit(I2C1);
    I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;
    I2C_InitStructure.I2C_OwnAddress1 = 0x00;
    I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
    I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_InitStructure.I2C_ClockSpeed = 300000;       // 300 kHz
    I2C_Init(I2C1, &I2C_InitStructure);
    I2C_Cmd(I2C1, ENABLE);
}

// 通过硬件 I2C 发送一个字节（命令或数据）
void OLED_WR_Byte(uint8_t dat, uint8_t cmd)
{
    uint8_t ctrl = cmd ? 0x40 : 0x00;
    uint32_t timeout;

    while (I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY));
    
    I2C_GenerateSTART(I2C1, ENABLE);
    timeout = 0xFFFF;
    while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT) && --timeout);
    if (!timeout) goto error;

    I2C_Send7bitAddress(I2C1, 0x78, I2C_Direction_Transmitter);
    timeout = 0xFFFF;
    while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED) && --timeout);
    if (!timeout) goto error;

    I2C_SendData(I2C1, ctrl);
    timeout = 0xFFFF;
    while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED) && --timeout);
    if (!timeout) goto error;

    I2C_SendData(I2C1, dat);
    timeout = 0xFFFF;
    while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED) && --timeout);
    if (!timeout) goto error;

    I2C_GenerateSTOP(I2C1, ENABLE);
    return;

error:
    I2C_GenerateSTOP(I2C1, ENABLE);
    I2C_Cmd(I2C1, DISABLE);
    I2C_DeInit(I2C1);
    I2C_Config();   // 复位后重新初始化
}

// ---------- 以下函数与软件版本完全相同，只是调用 OLED_WR_Byte ----------
void OLED_Set_Pos(uint8_t x, uint8_t y)
{
    OLED_WR_Byte(0xB0 + y, OLED_CMD);
    OLED_WR_Byte(((x & 0xF0) >> 4) | 0x10, OLED_CMD);
    OLED_WR_Byte(x & 0x0F, OLED_CMD);
}

void OLED_Clear(void)
{
    for (uint8_t i = 0; i < 8; i++) {
        OLED_Set_Pos(0, i);
        for (uint8_t j = 0; j < 128; j++)
            OLED_WR_Byte(0, OLED_DATA);
    }
}

void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t Char_Size)
{
    uint8_t c = chr - ' ';
    if (x > 120) { x = 0; y += 2; }
    if (Char_Size == 16) {
        OLED_Set_Pos(x, y);
        for (uint8_t i = 0; i < 8; i++)
            OLED_WR_Byte(F8X16[c * 16 + i], OLED_DATA);
        OLED_Set_Pos(x, y + 1);
        for (uint8_t i = 0; i < 8; i++)
            OLED_WR_Byte(F8X16[c * 16 + i + 8], OLED_DATA);
    } else {
        OLED_Set_Pos(x, y);
        for (uint8_t i = 0; i < 6; i++)
            OLED_WR_Byte(F6x8[c][i], OLED_DATA);
    }
}

void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *p, uint8_t Char_Size)
{
    while (*p) {
        OLED_ShowChar(x, y, *p, Char_Size);
        x += 8;
        if (x > 120) { x = 0; y += 2; }
        p++;
    }
}

static uint32_t oled_pow(uint8_t m, uint8_t n)
{
    uint32_t res = 1;
    while (n--) res *= m;
    return res;
}

void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size)
{
    for (uint8_t t = 0; t < len; t++) {
        uint8_t temp = (num / oled_pow(10, len - t - 1)) % 10;
        OLED_ShowChar(x + (size / 2) * t, y, temp + '0', size);
    }
}

void OLED_Init(void)
{
    I2C_Config();
    Delay_ms(800);
    // 初始化命令序列不变
    OLED_WR_Byte(0xAE, OLED_CMD);
    OLED_WR_Byte(0x00, OLED_CMD);
    OLED_WR_Byte(0x10, OLED_CMD);
    OLED_WR_Byte(0x40, OLED_CMD);
    OLED_WR_Byte(0xB0, OLED_CMD);
    OLED_WR_Byte(0x81, OLED_CMD);
    OLED_WR_Byte(0xFF, OLED_CMD);
    OLED_WR_Byte(0xA1, OLED_CMD);
    OLED_WR_Byte(0xA6, OLED_CMD);
    OLED_WR_Byte(0xA8, OLED_CMD);
    OLED_WR_Byte(0x3F, OLED_CMD);
    OLED_WR_Byte(0xC8, OLED_CMD);
    OLED_WR_Byte(0xD3, OLED_CMD);
    OLED_WR_Byte(0x00, OLED_CMD);
    OLED_WR_Byte(0xD5, OLED_CMD);
    OLED_WR_Byte(0x80, OLED_CMD);
    OLED_WR_Byte(0xD8, OLED_CMD);
    OLED_WR_Byte(0x05, OLED_CMD);
    OLED_WR_Byte(0xD9, OLED_CMD);
    OLED_WR_Byte(0xF1, OLED_CMD);
    OLED_WR_Byte(0xDA, OLED_CMD);
    OLED_WR_Byte(0x12, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD);
    OLED_WR_Byte(0x30, OLED_CMD);
    OLED_WR_Byte(0x8D, OLED_CMD);
    OLED_WR_Byte(0x14, OLED_CMD);
    OLED_WR_Byte(0xAF, OLED_CMD);
}