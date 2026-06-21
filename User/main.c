#include "stm32f10x.h"
#include "Delay.h"
#include "oled.h"
#include "key.h"
#include "PWM.h"
#include "stm32f10x_adc.h"
#include <stdlib.h>

// ---------- 硬件引脚定义 ----------
#define HALL_U_PIN   GPIO_Pin_7
#define HALL_U_PORT  GPIOA
#define HALL_V_PIN   GPIO_Pin_11
#define HALL_V_PORT  GPIOA
#define HALL_W_PIN   GPIO_Pin_8
#define HALL_W_PORT  GPIOB
#define EN_PIN       GPIO_Pin_11
#define EN_PORT      GPIOB

// ---------- 电流采样参数 ----------
#define ADC_REF_V       3.3f
#define ADC_RES         4095.0f
#define SHUNT_R         0.05f
#define AMP_GAIN        10.0f
#define OFFSET_V        1.48f

// ---------- 电机参数 ----------
#define POLE_PAIRS      7

// ---------- 控制参数 ----------
#define DUTY_MIN        5
#define DUTY_MAX        80
#define DUTY_DEFAULT    25          // 启动占空比
#define CLOSE_SPEED_THRESHOLD  50   // 切入闭环的转速阈值 (RPM)
#define OVERCURRENT_MA  2000

// ---------- 开环启动平滑参数 ----------
#define OPENLOOP_STEPS          6      // 换相步数
#define OPENLOOP_INIT_DELAY     25     // 初始换相延时 (ms)
#define OPENLOOP_FINAL_DELAY    6      // 最终换相延时 (ms)

// ---------- 换相表（正转） ----------
static const uint8_t comm_table_forward[8][3] = {
    {0,0,0},{1,0,0},{0,1,0},{1,0,0},{0,0,1},{0,0,1},{0,1,0},{0,0,0}
};
static const uint8_t comm_table_reverse[8][3] = {
    {0,0,0},{0,0,1},{0,0,1},{0,1,0},{1,0,0},{1,0,0},{0,1,0},{0,0,0}
};

// ---------- PI 控制器结构 ----------
typedef struct {
    float Kp, Ki, integral, integral_limit, output_limit;
} PI_Controller;

// ---------- 全局变量 ----------
volatile uint32_t sys_tick = 0;          // 系统毫秒计数
volatile uint32_t hall_timestamp = 0;    // 霍尔时间戳（每毫秒递增，不清零）
volatile uint8_t system_state = 0;       // 0待机,1预定位,2开环启动,3闭环运行,4故障
volatile uint16_t target_speed_rpm = 200;
volatile uint16_t actual_speed_rpm = 0;
volatile int16_t target_current_ma = 0;
volatile int16_t actual_current_ma = 0;
volatile uint8_t current_duty = DUTY_DEFAULT;
volatile uint8_t fault_flags = 0;

static uint8_t hall_old = 0;
static uint8_t hall_stable = 0;
static uint8_t direction = 0;            // 0正转, 1反转
static volatile uint32_t last_hall_time = 0;
static uint8_t hall_pending = 0;          // 待处理霍尔变化标志

static uint16_t adc_raw[3] = {0,0,0};
static int16_t current_ma[3] = {0,0,0};
static PI_Controller speed_pi, current_pi;
static uint32_t state_timer = 0;
static uint8_t openloop_step = 0;

// ---------- 毫秒计数器（由TIM3或SysTick提供） ----------
uint32_t millis(void) { return sys_tick; }

// ---------- 函数声明 ----------
static void SetCommutation(uint8_t hall_state, uint8_t duty);
static uint8_t ReadHallWithDebounce(void);
static void EnableDriver(void);
static void DisableDriver(void);
static void StopMotor(void);
static void StateMachine_Handler(void);
static void Speed_Calculate(void);
static void Fault_Check(void);
static void RefreshDisplay(void);
static uint8_t KeyPressed(uint8_t idx);

// ---------- 换相输出 ----------
static void SetCommutation(uint8_t hall_state, uint8_t duty)
{
    const uint8_t (*table)[3] = (direction == 0) ? comm_table_forward : comm_table_reverse;
    uint8_t u = table[hall_state][0] ? duty : 0;
    uint8_t v = table[hall_state][1] ? duty : 0;
    uint8_t w = table[hall_state][2] ? duty : 0;
    PWM_SetDuty(1, u);
    PWM_SetDuty(2, v);
    PWM_SetDuty(3, w);
}

// ---------- 霍尔读取 ----------
static uint8_t ReadHallWithDebounce(void)
{
    uint8_t raw = 0;
    raw |= (GPIO_ReadInputDataBit(HALL_U_PORT, HALL_U_PIN) << 2);
    raw |= (GPIO_ReadInputDataBit(HALL_V_PORT, HALL_V_PIN) << 1);
    raw |= (GPIO_ReadInputDataBit(HALL_W_PORT, HALL_W_PIN));
    return raw;
}

// ---------- 使能控制 ----------
static void EnableDriver(void) { GPIO_SetBits(EN_PORT, EN_PIN); }
static void DisableDriver(void) { GPIO_ResetBits(EN_PORT, EN_PIN); }
static void StopMotor(void)
{
    PWM_SetDuty(1,0); PWM_SetDuty(2,0); PWM_SetDuty(3,0);
    DisableDriver();
}

// ---------- 霍尔中断处理（仅记录时间戳，不执行换相） ----------
void EXTI_Handler(uint8_t pin)
{
    if (system_state == 3) {  // 仅在闭环阶段响应
        uint8_t hall = ReadHallWithDebounce();
        if (hall != hall_old && hall != 0 && hall != 7) {
            hall_old = hall;
            last_hall_time = hall_timestamp;
            hall_pending = 1;
            hall_stable = hall;
        }
    }
}

// ---------- EXTI 中断服务函数 ----------
void EXTI9_5_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line7) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line7);
        EXTI_Handler(7);
    }
    if (EXTI_GetITStatus(EXTI_Line8) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line8);
        EXTI_Handler(8);
    }
}
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line11) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line11);
        EXTI_Handler(11);
    }
}

// ---------- ADC 配置 ----------
static void ADC_Config(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
    ADC_InitTypeDef adc_init;
    adc_init.ADC_Mode = ADC_Mode_Independent;
    adc_init.ADC_ScanConvMode = DISABLE;
    adc_init.ADC_ContinuousConvMode = DISABLE;
    adc_init.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    adc_init.ADC_DataAlign = ADC_DataAlign_Right;
    adc_init.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &adc_init);
    ADC_Cmd(ADC1, ENABLE);
    ADC_ResetCalibration(ADC1);
    while(ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while(ADC_GetCalibrationStatus(ADC1));
}
static uint16_t ADC_Read(uint8_t channel)
{
    ADC_RegularChannelConfig(ADC1, channel, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while(!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));
    return ADC_GetConversionValue(ADC1);
}
static int16_t CalculateCurrent(uint16_t adc)
{
    float vin = (float)adc / ADC_RES * ADC_REF_V;
    float i = (vin - OFFSET_V) / (AMP_GAIN * SHUNT_R);
    return (int16_t)(i * 1000.0f);
}

// ---------- PI 控制器 ----------
static void PI_Init(PI_Controller *pi, float Kp, float Ki, float ilim, float olim)
{
    pi->Kp = Kp; pi->Ki = Ki;
    pi->integral_limit = ilim;
    pi->output_limit = olim;
    pi->integral = 0;
}
static float PI_Update(PI_Controller *pi, float setpoint, float feedback)
{
    float error = setpoint - feedback;
    pi->integral += error;
    if (pi->integral > pi->integral_limit) pi->integral = pi->integral_limit;
    if (pi->integral < -pi->integral_limit) pi->integral = -pi->integral_limit;
    float out = pi->Kp * error + pi->Ki * pi->integral;
    if (out > pi->output_limit) out = pi->output_limit;
    if (out < -pi->output_limit) out = -pi->output_limit;
    return out;
}

// ---------- 电流环（PWM中断调用） ----------
void CurrentLoop_Handler(void)
{
    if (system_state == 3) {
        actual_current_ma = current_ma[1];
        float duty_float = PI_Update(&current_pi, (float)target_current_ma, (float)actual_current_ma);
        if (duty_float > DUTY_MAX) duty_float = DUTY_MAX;
        if (duty_float < DUTY_MIN) duty_float = DUTY_MIN;
        current_duty = (uint8_t)(duty_float + 0.5f);
        if (hall_pending) {
            hall_pending = 0;
            SetCommutation(hall_stable, current_duty);
        }
    }
}

// ---------- 速度环 ----------
static void SpeedLoop_Handler(void)
{
    static uint32_t last_time = 0;
    if (system_state == 3) {
        if (millis() - last_time >= 10) {
            last_time = millis();
            float current_ref = PI_Update(&speed_pi, (float)target_speed_rpm, (float)actual_speed_rpm);
            if (current_ref > 2000.0f) current_ref = 2000.0f;
            if (current_ref < -2000.0f) current_ref = -2000.0f;
            target_current_ma = (int16_t)(current_ref + 0.5f);
        }
    }
}

// ---------- 状态机（含平滑开环加速） ----------
static void StateMachine_Handler(void)
{
    static uint8_t align_done = 0;
    static uint32_t align_start_time = 0;

    switch (system_state) {
        case 0: // 待机
            StopMotor();
            align_done = 0;
            break;
        case 1: // 预定位
            if (!align_done) {
                PWM_SetDuty(1, DUTY_DEFAULT);
                PWM_SetDuty(2, 0);
                PWM_SetDuty(3, 0);
                EnableDriver();
                align_start_time = millis();
                align_done = 1;
            } else if (millis() - align_start_time > 500) {
                system_state = 2;
                openloop_step = 0;
                state_timer = millis();
                align_done = 0;
            }
            break;
        case 2: { // 开环启动（平滑线性加速）
            static uint8_t force_seq[6] = {1,3,2,6,4,5};
            if (openloop_step < OPENLOOP_STEPS) {
                // 线性递减延时
                uint16_t current_delay = OPENLOOP_INIT_DELAY -
                    (OPENLOOP_INIT_DELAY - OPENLOOP_FINAL_DELAY) * openloop_step / (OPENLOOP_STEPS - 1);
                if (current_delay < OPENLOOP_FINAL_DELAY) current_delay = OPENLOOP_FINAL_DELAY;
                if (millis() - state_timer >= current_delay) {
                    state_timer = millis();
                    SetCommutation(force_seq[openloop_step], current_duty);
                    openloop_step++;
                }
            } else {
                // 检测霍尔信号，准备切入闭环
                uint8_t hall = ReadHallWithDebounce();
                if (hall != hall_old && hall != 0 && hall != 7) {
                    hall_old = hall;
                    hall_stable = hall;
                    last_hall_time = hall_timestamp;
                    if (actual_speed_rpm > CLOSE_SPEED_THRESHOLD) {
                        system_state = 3;
                        hall_pending = 0;
                    }
                }
                // 超时保护：重新预定位
                if (millis() - state_timer > 5000) {
                    system_state = 1;
                }
            }
            break;
        }
        case 3: // 闭环运行
            break;
        case 4: // 故障
            StopMotor();
            break;
        default:
            system_state = 0;
            break;
    }
}

// ---------- 转速计算（时间戳差值） ----------
static void Speed_Calculate(void)
{
    uint32_t dt = hall_timestamp - last_hall_time;
    if (dt > 0 && dt < 10000) {
        float elec_period_s = (float)dt / 1000.0f;
        float mech_rpm = 60.0f / (elec_period_s * 6.0f * POLE_PAIRS);
        actual_speed_rpm = (uint16_t)(actual_speed_rpm * 0.7f + mech_rpm * 0.3f);
    }
}

// ---------- 故障检查 ----------
static void Fault_Check(void)
{
    if (abs(current_ma[0]) > OVERCURRENT_MA || abs(current_ma[1]) > OVERCURRENT_MA || abs(current_ma[2]) > OVERCURRENT_MA)
        fault_flags |= 0x01;
    if (actual_speed_rpm < 20 && abs(actual_current_ma) > 500)
        fault_flags |= 0x02;
    if (fault_flags) system_state = 4;
}

// ---------- OLED 显示 ----------
static void ClearArea(uint8_t x, uint8_t y, uint8_t len)
{
    for (uint8_t i=0; i<len; i++) OLED_ShowChar(x+i*8, y, ' ', 16);
}
static void DrawStatic(void)
{
    OLED_Clear();
    OLED_ShowString(0,0,(uint8_t*)"Six-Step",16);
    OLED_ShowString(0,2,(uint8_t*)"Spd:   RPM",16);
    OLED_ShowString(0,4,(uint8_t*)"H:  I:   mA",16);
    OLED_ShowString(0,6,(uint8_t*)"Dty:   %  ",16);
}
static void RefreshDisplay(void)
{
    ClearArea(48,2,4); OLED_ShowNum(48,2,actual_speed_rpm,4,16);
    ClearArea(16,4,2); OLED_ShowNum(16,4,hall_stable,2,16);
    ClearArea(40,4,4); OLED_ShowNum(40,4,actual_current_ma,4,16);
    ClearArea(48,6,3); OLED_ShowNum(48,6,current_duty,3,16);
    ClearArea(96,0,4);
    const char* state_str[] = {"IDLE","ALIGN","OPEN","CLOSE","FAULT"};
    OLED_ShowString(96,0,(uint8_t*)state_str[system_state],16);
}

// ---------- 按键检测 ----------
static uint8_t KeyPressed(uint8_t idx)
{
    static uint8_t last[3] = {1,1,1};
    uint8_t cur = key_Scan_GPIO(idx);
    if (cur==0 && last[idx]==1) {
        Delay_ms(10);
        if (key_Scan_GPIO(idx)==0) {
            while(key_Scan_GPIO(idx)==0);
            Delay_ms(10);
            last[idx]=1;
            return 1;
        }
    }
    last[idx]=cur;
    return 0;
}

// ---------- EXTI 配置 ----------
static void EXTI_Config(void)
{
    GPIO_InitTypeDef gpio;
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource7);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource11);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource8);

    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;
    exti.EXTI_Line = EXTI_Line7; EXTI_Init(&exti);
    exti.EXTI_Line = EXTI_Line11; EXTI_Init(&exti);
    exti.EXTI_Line = EXTI_Line8; EXTI_Init(&exti);

    nvic.NVIC_IRQChannel = EXTI9_5_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = EXTI15_10_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority = 1;
    NVIC_Init(&nvic);
}

// ---------- TIM3 初始化（1ms 中断，提供 sys_tick 和 hall_timestamp） ----------
static void TIM3_Init(void)
{
    TIM_TimeBaseInitTypeDef tim;
    NVIC_InitTypeDef nvic;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    tim.TIM_Period = 1000 - 1;          // 1ms 中断
    tim.TIM_Prescaler = 72 - 1;
    tim.TIM_ClockDivision = 0;
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &tim);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);

    nvic.NVIC_IRQChannel = TIM3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(TIM3, ENABLE);
}

// ---------- TIM3 中断服务函数 ----------
void TIM3_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
        sys_tick++;
        hall_timestamp++;
    }
}

// ---------- 主函数 ----------
int main(void)
{
    OLED_Init();
    key_Init();
    PWM_Init();
    ADC_Config();
    EXTI_Config();
    TIM3_Init();        // 使用 TIM3 作为时间基准

    // 使能 PB11
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin = EN_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(EN_PORT, &gpio);
    GPIO_ResetBits(EN_PORT, EN_PIN);

    // 霍尔引脚
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Pin = HALL_U_PIN;
    GPIO_Init(HALL_U_PORT, &gpio);
    gpio.GPIO_Pin = HALL_V_PIN;
    GPIO_Init(HALL_V_PORT, &gpio);
    gpio.GPIO_Pin = HALL_W_PIN;
    GPIO_Init(HALL_W_PORT, &gpio);

    // 电流采样引脚 A4,A5,A6
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    gpio.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6;
    GPIO_Init(GPIOA, &gpio);

    PI_Init(&speed_pi, 0.5f, 0.05f, 1000.0f, 2000.0f);
    PI_Init(&current_pi, 0.8f, 0.1f, 500.0f, DUTY_MAX);

    DrawStatic();
    hall_old = ReadHallWithDebounce();
    hall_stable = hall_old;
    RefreshDisplay();
    StopMotor();

    uint32_t adc_counter = 0;

    while (1)
    {
        // 按键
        if (KeyPressed(0)) {
            target_speed_rpm += 50;
            if (target_speed_rpm > 1000) target_speed_rpm = 1000;
            RefreshDisplay();
        }
        if (KeyPressed(1)) {
            if (target_speed_rpm > 50) target_speed_rpm -= 50;
            else target_speed_rpm = 0;
            RefreshDisplay();
        }
        if (KeyPressed(2)) {
            if (system_state == 0 || system_state == 4) {
                system_state = 1;
                EnableDriver();
            } else {
                system_state = 0;
                StopMotor();
            }
            RefreshDisplay();
        }

        // 状态机
        StateMachine_Handler();

        // 速度环（闭环时）
        if (system_state == 3) SpeedLoop_Handler();

        // 电流采样（每200ms）
        if (++adc_counter >= 200) {
            adc_counter = 0;
            adc_raw[0] = ADC_Read(ADC_Channel_4);
            adc_raw[1] = ADC_Read(ADC_Channel_5);
            adc_raw[2] = ADC_Read(ADC_Channel_6);
            current_ma[0] = CalculateCurrent(adc_raw[0]);
            current_ma[1] = CalculateCurrent(adc_raw[1]);
            current_ma[2] = CalculateCurrent(adc_raw[2]);
            actual_current_ma = current_ma[1];
        }

        // 转速计算（每100ms）
        static uint32_t speed_timer = 0;
        if (millis() - speed_timer > 100) {
            speed_timer = millis();
            Speed_Calculate();
        }

        // 故障检查
        Fault_Check();
        if (fault_flags) {
            system_state = 4;
            StopMotor();
        }

        // 显示刷新（每100ms）
        static uint32_t disp_timer = 0;
        if (millis() - disp_timer > 100) {
            disp_timer = millis();
            RefreshDisplay();
        }

        Delay_ms(1);
    }
}