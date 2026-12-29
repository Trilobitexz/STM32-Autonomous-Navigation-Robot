#include "motor.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ================= L298N 方向腳位定義 ================= */
// 左前輪 FL (馬達 1, L298N #1 ENA=PA11, IN1=PC0, IN2=PC1)
#define IN1_PORT GPIOC
#define IN1_PIN  GPIO_PIN_0
#define IN2_PORT GPIOC
#define IN2_PIN  GPIO_PIN_1

// 右前輪 FR (馬達 3, L298N #1 ENB=PA10, IN3=PC2, IN4=PC3)
#define IN3_PORT GPIOC
#define IN3_PIN  GPIO_PIN_2
#define IN4_PORT GPIOC
#define IN4_PIN  GPIO_PIN_3

// 右後輪 RR (馬達 4, L298N #2 ENB=PA9, IN5=PC9, IN6=PC8)
#define IN5_PORT GPIOC
#define IN5_PIN  GPIO_PIN_9
#define IN6_PORT GPIOC
#define IN6_PIN  GPIO_PIN_8

// 左後輪 RL (馬達 2, L298N #2 ENA=PA8, IN7=PB9, IN8=PB8)
#define IN7_PORT GPIOB
#define IN7_PIN  GPIO_PIN_9
#define IN8_PORT GPIOB
#define IN8_PIN  GPIO_PIN_8
/* ===================================================== */

// 4 顆輪子狀態陣列 (索引 0:FL, 1:RL, 2:FR, 3:RR)
static WheelSpeedPID wheel_pid[4];
static float    target_rpm[4]   = {0.0f, 0.0f, 0.0f, 0.0f};
static float    current_rpm[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
static float    wheel_base_kp   = 6.0f;
static float    wheel_d_tau_s   = WHEEL_D_FILTER_TAU_S;
static uint16_t last_enc[4]     = {0U, 0U, 0U, 0U};
static int32_t  step_pulse[4]   = {0, 0, 0, 0};
static int32_t  odom_pulse[4]   = {0, 0, 0, 0};

// 滑動視窗 M 法緩衝區 (儲存最近 N 步脈衝差與實際 dt)
static int16_t  win_pulses[4][ENCODER_WINDOW_STEPS];
static float    win_dt[ENCODER_WINDOW_STEPS];
static uint8_t  win_head  = 0U;
static uint8_t  win_count = 0U;

static const int8_t enc_dir[4] = {ENC_DIR_FL, ENC_DIR_RL, ENC_DIR_FR, ENC_DIR_RR};
static const float wheel_kp_scale[4] = {1.5f, 1.5f, 1.5f, 1.5f};
static const float wheel_ki_scale[4] = {1.0f, 1.0f, 1.2f, 1.2f};
static const float wheel_kd_scale[4] = {0.5f, 0.5f, 0.5f, 0.5f};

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

// 在不動 .ioc 的前提下啟用 TIM2~TIM5 硬體輸入數位濾波器，抑制馬達碳刷與 PWM 切換雜訊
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
    if (dir > 0) {
        Set_Motor_Channel(motor_id, GPIO_PIN_SET, GPIO_PIN_RESET, speed);
    } else if (dir < 0) {
        Set_Motor_Channel(motor_id, GPIO_PIN_RESET, GPIO_PIN_SET, speed);
    } else {
        Set_Motor_Channel(motor_id, GPIO_PIN_RESET, GPIO_PIN_RESET, 0U);
    }
}

void Car_Forward(uint16_t speed) {
    Set_Motor(1U, 1, speed); Set_Motor(2U, 1, speed);
    Set_Motor(3U, 1, speed); Set_Motor(4U, 1, speed);
}

void Car_Stop(void) {
    Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
    Set_Motor(1U, 0, 0U); Set_Motor(2U, 0, 0U);
    Set_Motor(3U, 0, 0U); Set_Motor(4U, 0, 0U);
}

// L298N 電磁短接主動煞車 (IN1=0, IN2=0 且 EN>0，快速消除慣性滑行)
void Car_Active_Brake(uint16_t brake_pwm) {
    Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
    Set_Motor_Channel(1U, GPIO_PIN_RESET, GPIO_PIN_RESET, brake_pwm);
    Set_Motor_Channel(2U, GPIO_PIN_RESET, GPIO_PIN_RESET, brake_pwm);
    Set_Motor_Channel(3U, GPIO_PIN_RESET, GPIO_PIN_RESET, brake_pwm);
    Set_Motor_Channel(4U, GPIO_PIN_RESET, GPIO_PIN_RESET, brake_pwm);
}

void Car_Turn_Left(uint16_t speed) {
    Set_Motor(1U, -1, speed); Set_Motor(2U, -1, speed);
    Set_Motor(3U,  1, speed); Set_Motor(4U,  1, speed);
}

void Car_Turn_Right(uint16_t speed) {
    Set_Motor(1U,  1, speed); Set_Motor(2U,  1, speed);
    Set_Motor(3U, -1, speed); Set_Motor(4U, -1, speed);
}

void Car_Strafe_Left(uint16_t speed) {
    Set_Motor(1U, -1, speed); Set_Motor(2U,  1, speed);
    Set_Motor(3U,  1, speed); Set_Motor(4U, -1, speed);
}

void Car_Strafe_Right(uint16_t speed) {
    Set_Motor(1U,  1, speed); Set_Motor(2U, -1, speed);
    Set_Motor(3U, -1, speed); Set_Motor(4U,  1, speed);
}

static void Wheel_PID_Reset_Single(WheelSpeedPID *pid, float current_meas) {
    pid->integral = 0.0f;
    pid->prev_measurement = current_meas;
    pid->derivative_filtered = 0.0f;
    pid->measurement_initialized = 0U;
}

static float Wheel_PID_Compute(WheelSpeedPID *pid, float error,
                               float measured_rpm, float dt) {
    if (dt <= 0.0f || !isfinite(error) || !isfinite(measured_rpm)) return 0.0f;

    float p_out = pid->Kp * error;

    // 微分作用於回授轉速 (防 Derivative Kick)，並套用一階指數低通濾波器 (EMA)
    float d_rate = 0.0f;
    if (pid->measurement_initialized) {
        float raw_rate = (measured_rpm - pid->prev_measurement) / dt;
        if (pid->derivative_filter_tau_s > 0.0f) {
            float alpha_d = 1.0f - expf(-dt / pid->derivative_filter_tau_s);
            pid->derivative_filtered += alpha_d * (raw_rate - pid->derivative_filtered);
        } else {
            pid->derivative_filtered = raw_rate;
        }
        d_rate = pid->derivative_filtered;
    } else {
        pid->measurement_initialized = 1U;
        pid->derivative_filtered = 0.0f;
    }
    pid->prev_measurement = measured_rpm;
    float d_out = -pid->Kd * d_rate;

    // 條件式抗積分飽和 (Conditional Integration Anti-windup)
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

    float output = p_out + pid->Ki * pid->integral + d_out;
    if (output > pid->output_limit) output = pid->output_limit;
    else if (output < -pid->output_limit) output = -pid->output_limit;
    return output;
}

/* ----------------- 四輪轉速 PID 閉迴圈控制 ----------------- */
void Motor_PID_Init(float kp, float ki, float kd) {
    wheel_base_kp = kp;
    Reset_Encoder_Window();
    for (uint8_t i = 0U; i < 4U; i++) {
        wheel_pid[i].Kp = kp * wheel_kp_scale[i];
        wheel_pid[i].Ki = ki * wheel_ki_scale[i];
        wheel_pid[i].Kd = kd * wheel_kd_scale[i];
        wheel_pid[i].integral_limit = WHEEL_PID_INTEGRAL_LIMIT;
        wheel_pid[i].output_limit = WHEEL_PID_OUTPUT_LIMIT;
        wheel_pid[i].derivative_filter_tau_s = wheel_d_tau_s;
        Wheel_PID_Reset_Single(&wheel_pid[i], 0.0f);

        last_enc[i] = Read_Raw_Encoder(i);
        step_pulse[i] = 0;
        odom_pulse[i] = 0;
        target_rpm[i] = 0.0f;
        current_rpm[i] = 0.0f;
    }
}

void Motor_PID_Set_Base_Kp(float kp) {
    wheel_base_kp = kp;
    for (uint8_t i = 0U; i < 4U; i++) {
        wheel_pid[i].Kp = kp * wheel_kp_scale[i];
        Wheel_PID_Reset_Single(&wheel_pid[i], current_rpm[i]);
    }
}

float Motor_PID_Get_Base_Kp(void) {
    return wheel_base_kp;
}

void Motor_PID_Set_D_Filter_Tau(float tau_s) {
    if (!isfinite(tau_s) || tau_s < 0.0f) return;
    wheel_d_tau_s = tau_s;
    for (uint8_t i = 0U; i < 4U; i++) {
        wheel_pid[i].derivative_filter_tau_s = tau_s;
        wheel_pid[i].derivative_filtered = 0.0f;
        wheel_pid[i].measurement_initialized = 0U;
    }
}

float Motor_PID_Get_D_Filter_Tau(void) {
    return wheel_d_tau_s;
}

void Motor_PID_Get_Gains(uint8_t motor_id, float *kp, float *ki, float *kd,
                         float *integral_limit, float *output_limit) {
    if (motor_id < 1U || motor_id > 4U) return;

    const WheelSpeedPID *pid = &wheel_pid[motor_id - 1U];
    if (kp != NULL) *kp = pid->Kp;
    if (ki != NULL) *ki = pid->Ki;
    if (kd != NULL) *kd = pid->Kd;
    if (integral_limit != NULL) *integral_limit = pid->integral_limit;
    if (output_limit != NULL) *output_limit = pid->output_limit;
}

void Motor_PID_Reset(void) {
    Reset_Encoder_Window();
    for (uint8_t i = 0U; i < 4U; i++) {
        current_rpm[i] = 0.0f;
        step_pulse[i] = 0;
        last_enc[i] = Read_Raw_Encoder(i);
        Wheel_PID_Reset_Single(&wheel_pid[i], 0.0f);
    }
}

void Car_Set_Target_RPM(float fl_rpm, float rl_rpm, float fr_rpm, float rr_rpm) {
    const float requested[4] = {fl_rpm, rl_rpm, fr_rpm, rr_rpm};
    for (uint8_t i = 0U; i < 4U; i++) {
        // 正反轉跨越時清除積分，避免圓形軌跡過零點時積分殘留造成頓挫
        if ((target_rpm[i] > 1.0f && requested[i] < -1.0f) ||
            (target_rpm[i] < -1.0f && requested[i] > 1.0f)) {
            Wheel_PID_Reset_Single(&wheel_pid[i], current_rpm[i]);
        }
        target_rpm[i] = requested[i];
    }
}

void Car_Set_Target_Diff_RPM(float left_rpm, float right_rpm) {
    Car_Set_Target_RPM(left_rpm, left_rpm, right_rpm, right_rpm);
}

// 步驟 1：單次讀取硬體編碼器更新單步增量 (供里程計無重疊積分) 並以 50 ms 滑動窗 + 指數低通估速
void Motor_Sample_Encoders(float dt) {
    if (dt <= 0.0f) return;

    win_dt[win_head] = dt;
    if (win_count < ENCODER_WINDOW_STEPS) {
        win_count++;
    }

    for (uint8_t i = 0U; i < 4U; i++) {
        uint16_t now_cnt = Read_Raw_Encoder(i);
        int16_t delta = (int16_t)(now_cnt - last_enc[i]) * (int16_t)enc_dir[i];
        last_enc[i] = now_cnt;

        step_pulse[i] = (int32_t)delta;
        odom_pulse[i] += (int32_t)delta;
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

    for (uint8_t i = 0U; i < 4U; i++) {
        int32_t window_pulses = 0;
        for (uint8_t k = 0U; k < win_count; k++) {
            window_pulses += (int32_t)win_pulses[i][k];
        }

        float raw_window_rpm = ((float)window_pulses / ENCODER_PPR) * (60.0f / window_time_s);
        current_rpm[i] += alpha_rpm * (raw_window_rpm - current_rpm[i]);
    }
}

// 步驟 2：依最新目標 RPM 與實際濾波 RPM 執行含微分指數低通之四輪速度 PID 並輸出 PWM
void Motor_Apply_Speed_PID(float dt) {
    if (dt <= 0.0f) return;

    for (uint8_t i = 0U; i < 4U; i++) {
        float abs_target = fabsf(target_rpm[i]);
        if (abs_target < 1.2f) {
            Wheel_PID_Reset_Single(&wheel_pid[i], current_rpm[i]);
            Set_Motor((uint8_t)(i + 1U), 0, 0U);
            continue;
        }

        float error = target_rpm[i] - current_rpm[i];
        float correction = Wheel_PID_Compute(&wheel_pid[i], error, current_rpm[i], dt);
        float direction = (target_rpm[i] >= 0.0f) ? 1.0f : -1.0f;

        // 低速區 (1.2 ~ 10 RPM，如圓弧過零點與停位微調) 平滑銜接死區前饋，避免 200 PWM 階躍抖動
        float base_ff = (float)MOTOR_BASE_PWM;
        if (abs_target < 10.0f) {
            float ratio = (abs_target - 1.2f) / 8.8f;
            base_ff = (float)MOTOR_BASE_PWM * (0.65f + 0.35f * ratio);
        }

        float pwm_magnitude = base_ff + direction * correction;
        if (pwm_magnitude < 0.0f) pwm_magnitude = 0.0f;
        else if (pwm_magnitude > 1000.0f) pwm_magnitude = 1000.0f;

        Set_Motor((uint8_t)(i + 1U), (int8_t)direction, (uint16_t)pwm_magnitude);
    }
}

void Motor_Update_Speed_PID(float dt) {
    Motor_Sample_Encoders(dt);
    Motor_Apply_Speed_PID(dt);
}

/* ----------------- 里程輔助函式 ----------------- */
void Motor_Get_Step_Pulses(int32_t step_pulses_out[4]) {
    if (step_pulses_out == NULL) return;
    for (uint8_t i = 0U; i < 4U; i++) {
        step_pulses_out[i] = step_pulse[i];
    }
}

void Motor_Reset_Odom(void) {
    Reset_Encoder_Window();
    for (uint8_t i = 0U; i < 4U; i++) {
        odom_pulse[i] = 0;
        step_pulse[i] = 0;
        last_enc[i] = Read_Raw_Encoder(i);
    }
}

int32_t Motor_Get_Avg_Abs_Pulses(void) {
    int32_t sum = 0;
    for (uint8_t i = 0U; i < 4U; i++) {
        sum += labs(odom_pulse[i]);
    }
    return sum / 4;
}

float Motor_Get_Target_RPM(uint8_t motor_id) {
    if (motor_id < 1U || motor_id > 4U) return 0.0f;
    return target_rpm[motor_id - 1U];
}

float Motor_Get_Wheel_RPM(uint8_t motor_id) {
    if (motor_id < 1U || motor_id > 4U) return 0.0f;
    return current_rpm[motor_id - 1U];
}
