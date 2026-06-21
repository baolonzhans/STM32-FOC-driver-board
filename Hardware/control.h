#ifndef __CONTROL_H
#define __CONTROL_H

#include <stdint.h>

// PI 控制器结构
typedef struct {
    float Kp;
    float Ki;
    float integral_limit;
    float output_limit;
    float integral;
    float last_error;
} PI_Controller;

// 全局变量
extern volatile uint8_t system_state;        // 0:待机, 1:预定位, 2:开环启动, 3:闭环运行, 4:故障
extern volatile uint16_t target_speed_rpm;   // 目标转速 (RPM)
extern volatile uint16_t actual_speed_rpm;   // 实测转速 (RPM)
extern volatile int16_t target_current_ma;   // 目标电流 (mA)
extern volatile int16_t actual_current_ma;   // 实际电流 (mA)
extern volatile uint8_t current_duty;        // 当前占空比 (0~100)
extern volatile uint8_t fault_flags;         // 故障标志

void PI_Init(PI_Controller *pi, float Kp, float Ki, float ilim, float olim);
float PI_Update(PI_Controller *pi, float setpoint, float feedback);

void SpeedLoop_Handler(void);   // 速度环（在主循环中调用）
void CurrentLoop_Handler(void); // 电流环（在PWM中断中调用）

#endif