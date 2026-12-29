#include "motor.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ================= 方向腳位定義 ================= */
// 左前輪 FL (馬達 1)
#define IN1_PORT GPIOC
#define IN1_PIN  GPIO_PIN_0
#define IN2_PORT GPIOC
#define IN2_PIN  GPIO_PIN_1

// 右前輪 FR (馬達 3)
#define IN3_PORT GPIOC
#define IN3_PIN  GPIO_PIN_2
#define IN4_PORT GPIOC
#define IN4_PIN  GPIO_PIN_3

// 右後輪 RR (馬達 4)
#define IN5_PORT GPIOC
#define IN5_PIN  GPIO_PIN_9
#define IN6_PORT GPIOC
#define IN6_PIN  GPIO_PIN_8

// 左後輪 RL (馬達 2)
#define IN7_PORT GPIOB
#define IN7_PIN  GPIO_PIN_9
#define IN8_PORT GPIOB
#define IN8_PIN  GPIO_PIN_8
/* ============================================== */

// 4 顆輪子狀態陣列 (索引 0:FL, 1:RL, 2:FR, 3:RR)
static PID_Controller wheel_pid[4];
static float    target_rpm[4]              = {0.0f, 0.0f, 0.0f, 0.0f};
static float    current_rpm[4]             = {0.0f, 0.0f, 0.0f, 0.0f};
static float    previous_measured_rpm[4]   = {0.0f, 0.0f, 0.0f, 0.0f};
static float    wheel_d_filtered[4]        = {0.0f, 0.0f, 0.0f, 0.0f};
static uint8_t  wheel_d_initialized[4]     = {0U, 0U, 0U, 0U};
static float    wheel_base_kp              = 4.0f;
static uint16_t last_enc[4]                = {0U, 0U, 0U, 0U};
static int32_t  odom_pulse[4]              = {0, 0, 0, 0};

// 滑動視窗 M 法緩衝區 (60 ms 滑動窗，降低 20 ms 單步脈衝量化抖動)
static int16_t  win_pulses[4][ENCODER_WINDOW_STEPS];
static float    win_dt[ENCODER_WINDOW_STEPS];
static uint8_t  win_head  = 0U;
static uint8_t  win_count = 0U;

static const int8_t enc_dir[4] = {ENC_DIR_FL, ENC_DIR_RL, ENC_DIR_FR, ENC_DIR_RR};
static const float wheel_kp_scale[4] = {1.5f, 1.5f, 1.5f, 1.5f};
static const float wheel_ki_scale[4] = {1.0f, 1.0f, 1.2f, 1.2f};
static const float wheel_kd_scale[4] = {1.0f, 1.0f, 1.0f, 1.0f};

static uint16_t Read_Raw_Encoder(uint8_t idx) {
    switch (idx) {
        case 0U: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim2); // FL
        case 1U: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim4); // RL
        case 2U: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim5); // FR
        case 3U: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim3); // RR
        default: return 0U;
    }
}

static void Reset_Encoder_Window(void) {
    memset(win_pulses, 0, sizeof(win_pulses));
    memset(win_dt, 0, sizeof(win_dt));
    win_head = 0U;
    win_count = 0U;
}

static void Apply_Timer_IC_Filter(TIM_TypeDef *tim, uint32_t filter_nibble) {
    uint32_t flt = (filter_nibble & 0x0FU);
    uint32_t ccmr1 = tim->CCMR1;
    ccmr1 &= ~(TIM_CCMR1_IC1F_Msk | TIM_CCMR1_IC2F_Msk);
    ccmr1 |= (flt << TIM_CCMR1_IC1F_Pos) | (flt << TIM_CCMR1_IC2F_Pos);
    tim->CCMR1 = ccmr1;
}

void Motor_Encoder_HW_Filter_Init(void) {
    Apply_Timer_IC_Filter(TIM2, ENCODER_HW_IC_FILTER);
    Apply_Timer_IC_Filter(TIM3, ENCODER_HW_IC_FILTER);
    Apply_Timer_IC_Filter(TIM4, ENCODER_HW_IC_FILTER);
    Apply_Timer_IC_Filter(TIM5, ENCODER_HW_IC_FILTER);
}

static void Set_Motor_Channel(uint8_t motor_id, GPIO_PinState in_a,
                              GPIO_PinState in_b, uint16_t speed) {
    GPIO_TypeDef *port1, *port2;
    uint16_t pin1, pin2;
    uint32_t timer_channel;

    if (speed > 1000U) speed = 1000U;

    switch (motor_id) {
        case 1U: // 左前 FL
            port1 = IN1_PORT; pin1 = IN1_PIN;
            port2 = IN2_PORT; pin2 = IN2_PIN;
            timer_channel = TIM_CHANNEL_4; // PA11
            break;
        case 2U: // 左後 RL
            port1 = IN7_PORT; pin1 = IN7_PIN;
            port2 = IN8_PORT; pin2 = IN8_PIN;
            timer_channel = TIM_CHANNEL_1; // PA8
            break;
        case 3U: // 右前 FR
            port1 = IN3_PORT; pin1 = IN3_PIN;
            port2 = IN4_PORT; pin2 = IN4_PIN;
            timer_channel = TIM_CHANNEL_3; // PA10
            break;
        case 4U: // 右後 RR
            port1 = IN5_PORT; pin1 = IN5_PIN;
            port2 = IN6_PORT; pin2 = IN6_PIN;
            timer_channel = TIM_CHANNEL_2; // PA9
            break;
        default:
            return;
    }

    HAL_GPIO_WritePin(port1, pin1, in_a);
    HAL_GPIO_WritePin(port2, pin2, in_b);

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
    uint32_t ccr = ((uint32_t)speed * arr) / 1000U;
    __HAL_TIM_SET_COMPARE(&htim1, timer_channel, ccr);
}

/* ----------------- 基礎馬達驅動 (自動適配 TIM1 ARR) ----------------- */
void Set_Motor(uint8_t motor_id, int8_t dir, uint16_t speed) {
    if (dir == 1) {
        Set_Motor_Channel(motor_id, GPIO_PIN_SET, GPIO_PIN_RESET, speed);
    } else if (dir == -1) {
        Set_Motor_Channel(motor_id, GPIO_PIN_RESET, GPIO_PIN_SET, speed);
    } else {
        Set_Motor_Channel(motor_id, GPIO_PIN_RESET, GPIO_PIN_RESET, 0U);
    }
}

void Car_Forward(uint16_t speed) {
    Set_Motor(1, 1, speed); Set_Motor(2, 1, speed);
    Set_Motor(3, 1, speed); Set_Motor(4, 1, speed);
}

void Car_Stop(void) {
    Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
    Set_Motor(1, 0, 0); Set_Motor(2, 0, 0);
    Set_Motor(3, 0, 0); Set_Motor(4, 0, 0);
}

// L298N 電磁短接主動煞車 (遇障或急停時縮短慣性滑行距離)
void Car_Active_Brake(uint16_t brake_pwm) {
    Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
    Set_Motor_Channel(1U, GPIO_PIN_RESET, GPIO_PIN_RESET, brake_pwm);
    Set_Motor_Channel(2U, GPIO_PIN_RESET, GPIO_PIN_RESET, brake_pwm);
    Set_Motor_Channel(3U, GPIO_PIN_RESET, GPIO_PIN_RESET, brake_pwm);
    Set_Motor_Channel(4U, GPIO_PIN_RESET, GPIO_PIN_RESET, brake_pwm);
}

void Car_Turn_Left(uint16_t speed) {
    Set_Motor(1, -1, speed); Set_Motor(2, -1, speed);
    Set_Motor(3, 1, speed);  Set_Motor(4, 1, speed);
}

void Car_Turn_Right(uint16_t speed) {
    Set_Motor(1, 1, speed);  Set_Motor(2, 1, speed);
    Set_Motor(3, -1, speed); Set_Motor(4, -1, speed);
}

void Car_Strafe_Left(uint16_t speed) {
    Set_Motor(1, -1, speed); Set_Motor(2, 1, speed);
    Set_Motor(3, 1, speed);  Set_Motor(4, -1, speed);
}

void Car_Strafe_Right(uint16_t speed) {
    Set_Motor(1, 1, speed);  Set_Motor(2, -1, speed);
    Set_Motor(3, -1, speed); Set_Motor(4, 1, speed);
}

static float Wheel_PID_Compute(PID_Controller *pid, float error,
                               float measured_rpm, uint8_t wheel_idx, float dt) {
    if (dt <= 0.0f) return 0.0f;

    float p_out = pid->Kp * error;
    // 微分作用於回授轉速 (防 Derivative Kick)，並套用一階指數低通濾波器 (EMA)
    float d_rate = 0.0f;
    if (wheel_d_initialized[wheel_idx]) {
        float raw_rate = (measured_rpm - previous_measured_rpm[wheel_idx]) / dt;
        if (WHEEL_D_FILTER_TAU_S > 0.0f) {
            float alpha_d = 1.0f - expf(-dt / WHEEL_D_FILTER_TAU_S);
            wheel_d_filtered[wheel_idx] += alpha_d * (raw_rate - wheel_d_filtered[wheel_idx]);
        } else {
            wheel_d_filtered[wheel_idx] = raw_rate;
        }
        d_rate = wheel_d_filtered[wheel_idx];
    } else {
        wheel_d_initialized[wheel_idx] = 1U;
        wheel_d_filtered[wheel_idx] = 0.0f;
    }
    float d_out = -pid->Kd * d_rate;
    previous_measured_rpm[wheel_idx] = measured_rpm;

    float candidate_integral = pid->integral + error * dt;
    if (candidate_integral > pid->integral_limit) {
        candidate_integral = pid->integral_limit;
    } else if (candidate_integral < -pid->integral_limit) {
        candidate_integral = -pid->integral_limit;
    }

    float candidate_output = p_out + pid->Ki * candidate_integral + d_out;
    uint8_t drives_further_into_saturation =
        (candidate_output > pid->output_limit && error > 0.0f) ||
        (candidate_output < -pid->output_limit && error < 0.0f);
    if (!drives_further_into_saturation) {
        pid->integral = candidate_integral;
    }

    pid->prev_error = error;
    float output = p_out + pid->Ki * pid->integral + d_out;
    if (output > pid->output_limit) output = pid->output_limit;
    else if (output < -pid->output_limit) output = -pid->output_limit;
    return output;
}

/* ----------------- 四輪轉速 PID 閉迴圈控制 ----------------- */
void Motor_PID_Init(float kp, float ki, float kd) {
    wheel_base_kp = kp;
    Reset_Encoder_Window();
    for (int i = 0; i < 4; i++) {
        PID_Init(&wheel_pid[i], kp * wheel_kp_scale[i],
                 ki * wheel_ki_scale[i], kd * wheel_kd_scale[i],
                 WHEEL_PID_INTEGRAL_LIMIT, WHEEL_PID_OUTPUT_LIMIT);
        last_enc[i] = Read_Raw_Encoder((uint8_t)i);
        odom_pulse[i] = 0;
        target_rpm[i] = 0.0f;
        current_rpm[i] = 0.0f;
        previous_measured_rpm[i] = 0.0f;
        wheel_d_filtered[i] = 0.0f;
        wheel_d_initialized[i] = 0U;
    }
}

void Motor_PID_Set_Base_Kp(float kp) {
    wheel_base_kp = kp;
    for (int i = 0; i < 4; i++) {
        wheel_pid[i].Kp = kp * wheel_kp_scale[i];
        PID_Reset(&wheel_pid[i]);
        previous_measured_rpm[i] = current_rpm[i];
        wheel_d_filtered[i] = 0.0f;
        wheel_d_initialized[i] = 0U;
    }
}

float Motor_PID_Get_Base_Kp(void) {
    return wheel_base_kp;
}

void Motor_PID_Get_Gains(uint8_t motor_id, float *kp, float *ki, float *kd,
                         float *integral_limit, float *output_limit) {
    if (motor_id < 1U || motor_id > 4U) return;

    const PID_Controller *pid = &wheel_pid[motor_id - 1U];
    if (kp != NULL) *kp = pid->Kp;
    if (ki != NULL) *ki = pid->Ki;
    if (kd != NULL) *kd = pid->Kd;
    if (integral_limit != NULL) *integral_limit = pid->integral_limit;
    if (output_limit != NULL) *output_limit = pid->output_limit;
}

void Motor_PID_Reset(void) {
    Reset_Encoder_Window();
    for (int i = 0; i < 4; i++) {
        PID_Reset(&wheel_pid[i]);
        current_rpm[i] = 0.0f;
        previous_measured_rpm[i] = 0.0f;
        wheel_d_filtered[i] = 0.0f;
        wheel_d_initialized[i] = 0U;
        last_enc[i] = Read_Raw_Encoder((uint8_t)i);
    }
}

void Car_Set_Target_RPM(float fl_rpm, float rl_rpm, float fr_rpm, float rr_rpm) {
    const float requested[4] = {fl_rpm, rl_rpm, fr_rpm, rr_rpm};
    for (int i = 0; i < 4; i++) {
        if ((target_rpm[i] > 1.0f && requested[i] < -1.0f) ||
            (target_rpm[i] < -1.0f && requested[i] > 1.0f)) {
            PID_Reset(&wheel_pid[i]);
            wheel_d_filtered[i] = 0.0f;
            wheel_d_initialized[i] = 0U;
        }
        target_rpm[i] = requested[i];
    }
}

void Car_Set_Target_Diff_RPM(float left_rpm, float right_rpm) {
    Car_Set_Target_RPM(left_rpm, left_rpm, right_rpm, right_rpm);
}

// 每固定週期 (如 dt = 0.02s) 呼叫一次，以 60 ms 滑動視窗更新四輪實際 RPM 並輸出 PWM
void Motor_Update_Speed_PID(float dt) {
    if (dt <= 0.0f) return;

    win_dt[win_head] = dt;
    if (win_count < ENCODER_WINDOW_STEPS) {
        win_count++;
    }

    for (int i = 0; i < 4; i++) {
        uint16_t now_cnt = Read_Raw_Encoder((uint8_t)i);
        int16_t delta = (int16_t)(now_cnt - last_enc[i]) * enc_dir[i];
        last_enc[i] = now_cnt;
        odom_pulse[i] += delta;
        win_pulses[i][win_head] = delta;
    }
    win_head = (uint8_t)((win_head + 1U) % ENCODER_WINDOW_STEPS);

    float window_time_s = 0.0f;
    for (uint8_t k = 0U; k < win_count; k++) {
        window_time_s += win_dt[k];
    }
    if (window_time_s <= 1e-5f) window_time_s = dt;

    float alpha_rpm = (WHEEL_RPM_FILTER_TAU_S > 0.0f)
        ? (1.0f - expf(-dt / WHEEL_RPM_FILTER_TAU_S))
        : 1.0f;

    for (int i = 0; i < 4; i++) {
        int32_t window_pulses = 0;
        for (uint8_t k = 0U; k < win_count; k++) {
            window_pulses += (int32_t)win_pulses[i][k];
        }

        float raw_rpm = ((float)window_pulses / ENCODER_PPR) * (60.0f / window_time_s);
        current_rpm[i] += alpha_rpm * (raw_rpm - current_rpm[i]);

        if (target_rpm[i] > -1.0f && target_rpm[i] < 1.0f) {
            PID_Reset(&wheel_pid[i]);
            previous_measured_rpm[i] = current_rpm[i];
            wheel_d_filtered[i] = 0.0f;
            wheel_d_initialized[i] = 0U;
            Set_Motor((uint8_t)(i + 1), 0, 0);
            continue;
        }

        float error = target_rpm[i] - current_rpm[i];
        float correction = Wheel_PID_Compute(&wheel_pid[i], error,
                                             current_rpm[i], (uint8_t)i, dt);
        float direction = (target_rpm[i] >= 0.0f) ? 1.0f : -1.0f;
        float pwm_magnitude = (float)MOTOR_BASE_PWM + direction * correction;
        if (pwm_magnitude < 0.0f) pwm_magnitude = 0.0f;
        else if (pwm_magnitude > 1000.0f) pwm_magnitude = 1000.0f;
        Set_Motor((uint8_t)(i + 1), (int8_t)direction, (uint16_t)pwm_magnitude);
    }
}

/* ----------------- 里程輔助函式 ----------------- */
void Motor_Reset_Odom(void) {
    Reset_Encoder_Window();
    for (int i = 0; i < 4; i++) {
        odom_pulse[i] = 0;
        last_enc[i] = Read_Raw_Encoder((uint8_t)i);
    }
}

int32_t Motor_Get_Avg_Abs_Pulses(void) {
    int32_t sum = 0;
    for (int i = 0; i < 4; i++) {
        sum += labs(odom_pulse[i]);
    }
    return sum / 4;
}

float Motor_Get_Target_RPM(uint8_t motor_id) {
    if (motor_id < 1 || motor_id > 4) return 0.0f;
    return target_rpm[motor_id - 1];
}

float Motor_Get_Wheel_RPM(uint8_t motor_id) {
    if (motor_id < 1 || motor_id > 4) return 0.0f;
    return current_rpm[motor_id - 1];
}
