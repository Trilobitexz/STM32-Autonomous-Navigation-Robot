#include "motor.h"
#include <stdlib.h>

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

// 左後輪 RL (馬達 2)
#define IN5_PORT GPIOC
#define IN5_PIN  GPIO_PIN_9
#define IN6_PORT GPIOC
#define IN6_PIN  GPIO_PIN_8

// 右後輪 RR (馬達 4)
#define IN7_PORT GPIOB
#define IN7_PIN  GPIO_PIN_9
#define IN8_PORT GPIOB
#define IN8_PIN  GPIO_PIN_8
/* ============================================== */

// 4 顆輪子狀態陣列 (索引 0:FL, 1:RL, 2:FR, 3:RR)
static PID_Controller wheel_pid[4];
static float   target_rpm[4]  = {0.0f, 0.0f, 0.0f, 0.0f};
static float   current_rpm[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float   previous_measured_rpm[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float   wheel_base_kp = 4.0f;
static uint16_t last_enc[4]   = {0, 0, 0, 0};
static int32_t  odom_pulse[4] = {0, 0, 0, 0};

static const int8_t enc_dir[4] = {ENC_DIR_FL, ENC_DIR_RL, ENC_DIR_FR, ENC_DIR_RR};
// First-pass per-wheel trim: a settled 85 RPM log window showed left wheels
// above target and the right pair below target; confirm with the next fixed run.
static const float wheel_kp_scale[4] = {1.5f, 1.5f, 1.5f, 1.5f};
static const float wheel_ki_scale[4] = {1.0f, 1.0f, 1.2f, 1.2f};
static const float wheel_kd_scale[4] = {0.5f, 0.5f, 0.5f, 0.5f};

// 取得對應輪子的編碼器計數值
static uint16_t Read_Raw_Encoder(uint8_t idx) {
    switch (idx) {
        case 0: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim2); // FL
        case 1: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim4); // RL
        case 2: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim5); // FR
        case 3: return (uint16_t)__HAL_TIM_GET_COUNTER(&htim3); // RR
        default: return 0;
    }
}

/* ----------------- 基礎馬達驅動 (自動適配 TIM1 ARR) ----------------- */
void Set_Motor(uint8_t motor_id, int8_t dir, uint16_t speed) {
    GPIO_TypeDef *port1, *port2;
    uint16_t pin1, pin2;
    uint32_t timer_channel;

    if (speed > 1000U) speed = 1000U;

    switch (motor_id) {
            case 1: // 左前 FL
                port1 = IN1_PORT; pin1 = IN1_PIN;
                port2 = IN2_PORT; pin2 = IN2_PIN;
                timer_channel = TIM_CHANNEL_4; // PA11
                break;
            case 2: // 左後 RL (與原本 case 4 對調)
                port1 = IN7_PORT; pin1 = IN7_PIN;
                port2 = IN8_PORT; pin2 = IN8_PIN;
                timer_channel = TIM_CHANNEL_1; // PA8
                break;
            case 3: // 右前 FR
                port1 = IN3_PORT; pin1 = IN3_PIN;
                port2 = IN4_PORT; pin2 = IN4_PIN;
                timer_channel = TIM_CHANNEL_3; // PA10
                break;
            case 4: // 右後 RR (與原本 case 2 對調)
                port1 = IN5_PORT; pin1 = IN5_PIN;
                port2 = IN6_PORT; pin2 = IN6_PIN;
                timer_channel = TIM_CHANNEL_2; // PA9
                break;
            default:
                return;
        }

    if (dir == 1) {
        HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_RESET);
    } else if (dir == -1) {
        HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_RESET);
        speed = 0;
    }

    // 依 TIM1 實際 ARR 比例換算 CCR (0~1000 對應 0%~100%)
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
    uint32_t ccr = ((uint32_t)speed * arr) / 1000U;
    __HAL_TIM_SET_COMPARE(&htim1, timer_channel, ccr);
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
    // 微分作用於回授轉速，避免目標 RPM 改變時產生 derivative kick。
    float measurement_derivative =
        (measured_rpm - previous_measured_rpm[wheel_idx]) / dt;
    float d_out = -pid->Kd * measurement_derivative;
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
    for (int i = 0; i < 4; i++) {
        // 限制積分項，避免加減速與轉向時累積過多 PWM 輸出。
        PID_Init(&wheel_pid[i], kp * wheel_kp_scale[i],
                 ki * wheel_ki_scale[i], kd * wheel_kd_scale[i],
                 WHEEL_PID_INTEGRAL_LIMIT, WHEEL_PID_OUTPUT_LIMIT);
        last_enc[i] = Read_Raw_Encoder(i);
        odom_pulse[i] = 0;
        target_rpm[i] = 0.0f;
        current_rpm[i] = 0.0f;
        previous_measured_rpm[i] = 0.0f;
    }
}

void Motor_PID_Set_Base_Kp(float kp) {
    wheel_base_kp = kp;
    for (int i = 0; i < 4; i++) {
        wheel_pid[i].Kp = kp * wheel_kp_scale[i];
        PID_Reset(&wheel_pid[i]);
        previous_measured_rpm[i] = current_rpm[i];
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
    for (int i = 0; i < 4; i++) {
        PID_Reset(&wheel_pid[i]);
        current_rpm[i] = 0.0f;
        previous_measured_rpm[i] = 0.0f;
        last_enc[i] = Read_Raw_Encoder(i);
    }
}

void Car_Set_Target_RPM(float fl_rpm, float rl_rpm, float fr_rpm, float rr_rpm) {
    const float requested[4] = {fl_rpm, rl_rpm, fr_rpm, rr_rpm};
    for (int i = 0; i < 4; i++) {
        if ((target_rpm[i] > 1.0f && requested[i] < -1.0f) ||
            (target_rpm[i] < -1.0f && requested[i] > 1.0f)) {
            PID_Reset(&wheel_pid[i]);
        }
        target_rpm[i] = requested[i];
    }
}

void Car_Set_Target_Diff_RPM(float left_rpm, float right_rpm) {
    Car_Set_Target_RPM(left_rpm, left_rpm, right_rpm, right_rpm);
}

// 每固定週期 (如 dt = 0.02s) 呼叫一次，更新四輪實際 RPM 並輸出 PWM
void Motor_Update_Speed_PID(float dt) {
    for (int i = 0; i < 4; i++) {
        uint16_t now_cnt = Read_Raw_Encoder(i);
        // 利用 uint16_t 減法轉 int16_t 自動處理 0 <-> 65535 溢位
        int16_t delta = (int16_t)(now_cnt - last_enc[i]) * enc_dir[i];
        last_enc[i] = now_cnt;
        odom_pulse[i] += delta;

        // 20 ms 的脈衝差分會有量化抖動；先做約 40 ms 時間常數的低通濾波。
        float raw_rpm = ((float)delta / ENCODER_PPR) * (60.0f / dt);
        float alpha = dt / (WHEEL_RPM_FILTER_TAU_S + dt);
        current_rpm[i] += alpha * (raw_rpm - current_rpm[i]);

        // 若目標速度幾乎為 0，直接煞停避免抖動
        if (target_rpm[i] > -1.0f && target_rpm[i] < 1.0f) {
            PID_Reset(&wheel_pid[i]);
            previous_measured_rpm[i] = current_rpm[i];
            Set_Motor(i + 1, 0, 0);
            continue;
        }

        float error = target_rpm[i] - current_rpm[i];
        float correction = Wheel_PID_Compute(&wheel_pid[i], error,
                                             current_rpm[i], (uint8_t)i, dt);
        float direction = (target_rpm[i] >= 0.0f) ? 1.0f : -1.0f;
        float pwm_magnitude = (float)MOTOR_BASE_PWM + direction * correction;
        if (pwm_magnitude < 0.0f) pwm_magnitude = 0.0f;
        else if (pwm_magnitude > 1000.0f) pwm_magnitude = 1000.0f;
        Set_Motor(i + 1, (int8_t)direction, (uint16_t)pwm_magnitude);
    }
}

/* ----------------- 里程輔助函式 ----------------- */
void Motor_Reset_Odom(void) {
    for (int i = 0; i < 4; i++) {
        odom_pulse[i] = 0;
        last_enc[i] = Read_Raw_Encoder(i);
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
