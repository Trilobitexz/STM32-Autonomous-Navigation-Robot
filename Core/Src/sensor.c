#include "sensor.h"
#include <math.h>

/* ================= 腳位定義區 ================= */
// 5 路循跡模組 (TCRT5000)
#define Track_L2_GPIO_Port GPIOB
#define Track_L2_Pin       GPIO_PIN_13
#define Track_L1_GPIO_Port GPIOB
#define Track_L1_Pin       GPIO_PIN_14
#define Track_M_GPIO_Port  GPIOB
#define Track_M_Pin        GPIO_PIN_15
#define Track_R1_GPIO_Port GPIOB
#define Track_R1_Pin       GPIO_PIN_1
#define Track_R2_GPIO_Port GPIOB
#define Track_R2_Pin       GPIO_PIN_2

// 超音波模組 (HC-SR04)
#define TRIG_GPIO_Port     GPIOC
#define TRIG_Pin           GPIO_PIN_10
#define ECHO_GPIO_Port     GPIOC
#define ECHO_Pin           GPIO_PIN_11
/* ============================================== */

/* ----------------- 1. DWT 微秒計時 ----------------- */
void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void Delay_us(uint32_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (HAL_RCC_GetHCLKFreq() / 1000000U);
    while ((DWT->CYCCNT - start) < ticks);
}

/* ----------------- 2. 5 路 TCRT5000 循跡 ----------------- */
uint8_t Read_Track_Sensor(void) {
    uint8_t raw = 0;
    raw |= (HAL_GPIO_ReadPin(Track_L2_GPIO_Port, Track_L2_Pin) << 4);
    raw |= (HAL_GPIO_ReadPin(Track_L1_GPIO_Port, Track_L1_Pin) << 3);
    raw |= (HAL_GPIO_ReadPin(Track_M_GPIO_Port,  Track_M_Pin)  << 2);
    raw |= (HAL_GPIO_ReadPin(Track_R1_GPIO_Port, Track_R1_Pin) << 1);
    raw |= (HAL_GPIO_ReadPin(Track_R2_GPIO_Port, Track_R2_Pin) << 0);

#if LINE_ACTIVE_HIGH
    return raw;
#else
    return (~raw) & 0x1F;
#endif
}

// 轉換為 -2.0 ~ +2.0 偏移誤差 (負值:黑線在左需左轉，正值:黑線在右需右轉)
float Get_Line_Error(uint8_t sensor_val, float *last_error) {
    const float weights[5] = {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f};
    float sum = 0.0f;
    int active_count = 0;

    for (int i = 0; i < 5; i++) {
        if ((sensor_val >> (4 - i)) & 0x01) {
            sum += weights[i];
            active_count++;
        }
    }

    if (active_count > 0) {
        *last_error = sum / (float)active_count;
        return *last_error;
    } else {
        // 完全脫線時，依最後一次偏移方向加大轉向找回黑線
        return (*last_error >= 0.0f) ? 2.5f : -2.5f;
    }
}

/* ----------------- 3. HC-SR04 超音波測距 (含超時保護) ----------------- */
float Read_Ultrasonic_Distance(void) {
    uint32_t us_per_tick   = HAL_RCC_GetHCLKFreq() / 1000000U;
    uint32_t timeout_ticks = 25000U * us_per_tick; // 25ms 超時 (約 4.2m)

    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
    Delay_us(10);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);

    uint32_t wait_start = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_RESET) {
        if ((DWT->CYCCNT - wait_start) > timeout_ticks) return 999.0f;
    }

    uint32_t echo_start = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET) {
        if ((DWT->CYCCNT - echo_start) > timeout_ticks) return 999.0f;
    }

    uint32_t pulse_us = (DWT->CYCCNT - echo_start) / us_per_tick;
    return (float)pulse_us * 0.01715f; // 公分 (cm)
}

/* ----------------- 4. PID 核心運算 ----------------- */
void PID_Init(PID_Controller *pid, float kp, float ki, float kd, float i_limit, float out_limit) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->derivative_filtered = 0.0f;
    pid->derivative_filter_tau_s = 0.0f;
    pid->derivative_initialized = 0U;
    pid->integral_limit = i_limit;
    pid->output_limit = out_limit;
}

void PID_Set_Derivative_Filter_Tau(PID_Controller *pid, float tau_s) {
    if (pid == NULL || !isfinite(tau_s) || tau_s < 0.0f) return;
    pid->derivative_filter_tau_s = tau_s;
    pid->derivative_filtered = 0.0f;
    pid->derivative_initialized = 0U;
}

void PID_Reset(PID_Controller *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->derivative_filtered = 0.0f;
    pid->derivative_initialized = 0U;
}

float PID_Compute(PID_Controller *pid, float error, float dt) {
    if (pid == NULL || !isfinite(error) || !isfinite(dt) || dt <= 0.0f) return 0.0f;

    float p_out = pid->Kp * error;

    pid->integral += error * dt;
    if (pid->integral > pid->integral_limit)       pid->integral = pid->integral_limit;
    else if (pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;
    float i_out = pid->Ki * pid->integral;

    float derivative = 0.0f;
    if (pid->derivative_initialized) {
        float raw_derivative = (error - pid->prev_error) / dt;
        if (pid->derivative_filter_tau_s > 0.0f) {
            float alpha = 1.0f - expf(-dt / pid->derivative_filter_tau_s);
            pid->derivative_filtered += alpha *
                (raw_derivative - pid->derivative_filtered);
        } else {
            pid->derivative_filtered = raw_derivative;
        }
        derivative = pid->derivative_filtered;
    } else {
        // Seed from the first measurement instead of differentiating from zero.
        pid->derivative_initialized = 1U;
        pid->derivative_filtered = 0.0f;
    }
    float d_out = pid->Kd * derivative;
    pid->prev_error = error;

    float output = p_out + i_out + d_out;
    if (output > pid->output_limit)       output = pid->output_limit;
    else if (output < -pid->output_limit) output = -pid->output_limit;

    return output;
}
