#ifndef SENSOR_H
#define SENSOR_H

#include "main.h"

// TCRT5000 邏輯極性：壓到黑線輸出 1 設為 1；壓到黑線輸出 0 則改為 0
#define LINE_ACTIVE_HIGH  1

// 通用 PID 控制器結構體 (循跡外環與馬達轉速內環共用)
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float prev_error;
    float derivative_filtered;
    float derivative_filter_tau_s;
    uint8_t derivative_initialized;
    float integral_limit; // 積分限幅 (抗飽和 Anti-windup)
    float output_limit;   // 輸出限幅
} PID_Controller;

// DWT 硬體微秒計時 (不佔用 TIM1~TIM5)
void DWT_Init(void);
void Delay_us(uint32_t us);

// 感測器讀取與誤差計算
uint8_t Read_Track_Sensor(void);
float Get_Line_Error(uint8_t sensor_val, float *last_error);
float Read_Ultrasonic_Distance(void);

// PID 演算法函式
void PID_Init(PID_Controller *pid, float kp, float ki, float kd, float i_limit, float out_limit);
void PID_Set_Derivative_Filter_Tau(PID_Controller *pid, float tau_s);
float PID_Compute(PID_Controller *pid, float error, float dt);
void PID_Reset(PID_Controller *pid);

#endif /* SENSOR_H */
