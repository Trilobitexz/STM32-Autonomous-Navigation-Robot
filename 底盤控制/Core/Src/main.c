/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 麥克納姆輪純底盤軌跡控制 (順時針 105cm 方形 + 直徑 50cm 圓形)
  *                   無外部感測器；整合四輪編碼器里程計、梯形加減速前饋與位姿 PID
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    CHASSIS_STATE_IDLE = 0U,
    CHASSIS_STATE_COUNTDOWN = 1U,
    CHASSIS_STATE_RUNNING = 2U,
    CHASSIS_STATE_BRAKING = 3U
} ChassisRunState;

typedef enum {
    TRAJ_MODE_NONE = 0U,
    TRAJ_MODE_SQUARE_CCW = 1U, // 逆時針 105 cm 方形：前進 -> 左移 -> 後退 -> 右移
    TRAJ_MODE_CIRCLE_CCW = 2U  // 逆時針 直徑 50 cm 圓形：往前出發向左轉彎繞一圈回起點 (不平移)
} TrajectoryMode;

typedef enum {
    BTN_EVENT_NONE = 0U,
    BTN_EVENT_SHORT_PRESS = 1U, // 短按放開 (< 1.0 s)：啟動方形
    BTN_EVENT_LONG_PRESS = 2U,  // 長按放開 (>= 1.0 s)：啟動圓形
    BTN_EVENT_PRESS_EDGE = 3U   // 按下瞬間：運行中立即急停
} ButtonEvent;

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float integral_limit;
    float prev_measurement;
    float derivative_filtered;
    float derivative_filter_tau_s;
    uint8_t measurement_valid;
} ChassisPID;

typedef struct {
    float x_mm;
    float y_mm;
    float heading_rad;
} ChassisOdometry;

typedef struct {
    float total_length_mm;
    float cruise_speed_mm_s;
    float accel_mm_s2;
    float peak_speed_mm_s;
    float ramp_time_s;
    float cruise_time_s;
    float ramp_dist_mm;
    float total_time_s;
} TrapezoidProfile;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PI_F                        3.14159265358979323846f

// --- 1. 實測底盤幾何參數 (mm) ---
#define WHEEL_DIAMETER_MM           60.0f
#define WHEELBASE_MM                120.0f
#define FRONT_TRACK_MM              145.0f
#define REAR_TRACK_MM               130.0f

// --- 2. 競賽軌跡預設尺寸與方形模式 (mm) ---
#define SQUARE_USE_TURN_90          1       // 1 = 方案 B (純直行 105cm + 原地逆時針轉 90 度，不橫移); 0 = 方案 A (全向橫移)
#define DEFAULT_SQUARE_SIDE_MM      1085.0f // 目標 105 cm (+3.3% 補償高速輪胎滑移與有效輪徑)
#define DEFAULT_CIRCLE_DIAMETER_MM  500.0f  // 圓形直徑 50 cm (半徑 25 cm)
#define DEFAULT_TURN90_SCALE        0.95f   // 90 度原地旋轉比例校正 (精修於 0.93 與 0.97 正中)

// --- 3. 控制週期與按鈕／倒數參數 ---
#define CONTROL_INTERVAL_MS         10U     // 100 Hz 閉迴圈控制 (搭配 50 ms 滑動窗測速)
#define TELEMETRY_INTERVAL_MS       100U    // 10 Hz 非阻塞 UART 遙測
#define BUTTON_DEBOUNCE_MS          30U
#define BUTTON_LONG_PRESS_MS        1000U   // 長按 >= 1 秒切換為圓形
#define PRESTART_COUNTDOWN_MS       800U    // 放開按鈕後倒數 0.8 秒再歸零起跑，避免手指推歪車頭
#define ACTIVE_BRAKE_MS             120U    // 結束或急停時短暫電磁煞車時間
#define CORNER_DWELL_MS             250U    // 角點／終點停穩確認時間
#define SEGMENT_SETTLE_TIMEOUT_MS   2500U   // 單段收斂逾時保護 (防卡死)
#define RUN_TIMEOUT_MS              90000U  // 全程安全逾時 90 秒

// --- 4. 梯形速度剖面與運動限制 ---
#define DEFAULT_SQUARE_SPEED_MM_S   500.0f  // 方形直行段巡航速度 50.0 cm/s (~159 RPM)
#define DEFAULT_STRAFE_SPEED_MM_S   180.0f  // 方形橫移段巡航速度 (方案 A 使用)
#define DEFAULT_STRAFE_REAR_SCALE   0.74f   // 橫移專用後輪平衡係數 (方案 A 使用，僅作用於 body_vy)
#define TURN_90_SPEED_RAD_S         3.20f   // 方案 B 原地轉 90 度巡航角速度 (~183 deg/s)
#define TURN_90_ACCEL_RAD_S2        8.00f   // 方案 B 原地轉 90 度角加速度
#define TURN_90_KP                  2.80f   // 方案 B 原地轉 90 度角度追蹤增益
#define TURN_90_MIN_OMEGA_RAD_S     0.55f   // 方案 B 終點微調最低角速度 (克服旋轉靜摩擦防卡頓)
#define TURN_90_TOLERANCE_RAD       0.100f  // 約 5.7 度轉角收斂容差 (消除終點來回微調頓挫)
#define SQUARE_ACCEL_MM_S2          1000.0f // 方形加減速度
#define DEFAULT_CIRCLE_SPEED_MM_S   390.0f  // 圓形切向巡航速度 39.0 cm/s (外側輪約 190 RPM，純前向+轉向)
#define CIRCLE_ACCEL_MM_S2          850.0f  // 圓形沿弧長加減速度
#define MAX_TOTAL_SPEED_MM_S        650.0f  // 前饋 + 回授合成線速度上限
#define POS_CORRECTION_LIMIT_MM_S   160.0f  // 位姿回授最大修正速度
#define MIN_SETTLE_SPEED_MM_S       35.0f   // 終點微調最低克服靜摩擦速度
#define MAX_ANGULAR_SPEED_RAD_S     1.60f   // 方形航向鎖定角速度上限
#define CIRCLE_MAX_OMEGA_RAD_S      3.80f   // 圓形轉向角速度上限 (v/R + 修正量)
#define MAX_WHEEL_RPM               260.0f  // 單輪上限 260 RPM (超限時四輪等比例縮放保方向)

// --- 5. 收斂容差 ---
#define POSITION_TOLERANCE_MM       15.0f   // 1.5 cm 位置收斂容差
#define HEADING_TOLERANCE_RAD       0.061f  // 約 3.5 度航向收斂容差

// --- 6. 內環輪速 PID 與外環位姿 PID 參數 (皆含微分項指數低通濾波) ---
#define EXPERIMENT_MOTOR_KP         6.0f
#define EXPERIMENT_MOTOR_KI         6.5f
#define EXPERIMENT_MOTOR_KD         0.02f

#define POSITION_KP                 1.20f
#define POSITION_KI                 0.08f
#define POSITION_KD                 0.06f
#define POSITION_I_LIMIT            600.0f
#define POSE_D_FILTER_TAU_S         0.040f  // 外環 D 項指數低通時間常數 40 ms

#define HEADING_KP                  2.80f   // 強化橫移抗偏航鎖定剛性
#define HEADING_KI                  0.25f
#define HEADING_KD                  0.12f
#define HEADING_I_LIMIT             1.5f

// 圓形差速切線追蹤增益 (Kanayama 非完整約束追蹤律，body_vy 恆為 0)
#define CIRCLE_ALONG_KP             1.20f   // 前後距離誤差 -> 修正前進速度
#define CIRCLE_HEADING_KP           2.20f   // 切線航向誤差 -> 修正角速度
#define CIRCLE_CROSS_KP             0.0045f // 橫向偏離誤差 (mm) -> 修正角速度 (rad/s)

// Nucleo-F446RE 板載綠色 LED (LD2 = PA5，與 TIM1~TIM5 / L298N 完全無衝突)
#define LD2_GPIO_Port               GPIOA
#define LD2_Pin                     GPIO_PIN_5

#define UART_TX_RING_SIZE           1024U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static ChassisPID position_x_pid;
static ChassisPID position_y_pid;
static ChassisPID heading_pid;
static ChassisOdometry odometry;
static TrapezoidProfile active_profile;

static ChassisRunState chassis_state = CHASSIS_STATE_IDLE;
static TrajectoryMode active_mode = TRAJ_MODE_NONE;
static uint8_t button_hold_long_indicated = 0U;

static float configured_square_side_mm = DEFAULT_SQUARE_SIDE_MM;
static float configured_circle_diameter_mm = DEFAULT_CIRCLE_DIAMETER_MM;
static float configured_square_speed_mm_s = DEFAULT_SQUARE_SPEED_MM_S;
static float configured_strafe_speed_mm_s = DEFAULT_STRAFE_SPEED_MM_S;
static float configured_strafe_rear_scale = DEFAULT_STRAFE_REAR_SCALE;
static float configured_turn90_scale = DEFAULT_TURN90_SCALE;
static float configured_circle_speed_mm_s = DEFAULT_CIRCLE_SPEED_MM_S;
static float configured_pose_d_tau_s = POSE_D_FILTER_TAU_S;

static uint8_t segment_index = 0U;
static uint8_t dwell_active = 0U;
static uint32_t state_started_ms = 0U;
static uint32_t run_started_ms = 0U;
static uint32_t segment_started_ms = 0U;
static uint32_t dwell_started_ms = 0U;
static uint32_t last_control_ms = 0U;
static uint32_t last_telemetry_ms = 0U;

static float current_ref_x_mm = 0.0f;
static float current_ref_y_mm = 0.0f;
static float seg_start_x_mm = 0.0f;
static float seg_start_y_mm = 0.0f;
static float seg_start_heading_rad = 0.0f;

// 圓形誤差統計 (供結束時評估徑向誤差與閉合度)
static float circle_radial_err_sum_mm = 0.0f;
static float circle_radial_err_max_mm = 0.0f;
static uint32_t circle_radial_samples = 0U;

// 非阻塞 UART 傳送環形緩衝區 (避免 100 Hz 控制迴圈被 printf 阻塞)
static char uart_tx_ring[UART_TX_RING_SIZE];
static uint16_t uart_tx_head = 0U;
static uint16_t uart_tx_tail = 0U;
static char stop_reason_buf[24] = "NONE";
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void Init_LD2_LED(void);
static void Update_Status_LED(uint32_t now);
static void UART_Queue_Write(const char *data, size_t len);
static void UART_Queue_Printf(const char *fmt, ...);
static void Service_UART_Tx(void);
static void Flush_UART_Tx(uint32_t timeout_ms);
static void Poll_UART_Command(uint32_t now);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *buffer, int length) {
    (void)file;
    if (length > 0) {
        UART_Queue_Write(buffer, (size_t)length);
    }
    return length;
}

static void UART_Queue_Write(const char *data, size_t len) {
    for (size_t i = 0U; i < len; i++) {
        uint16_t next = (uint16_t)((uart_tx_head + 1U) % UART_TX_RING_SIZE);
        if (next == uart_tx_tail) {
            // 若緩衝區滿，非阻塞丟棄最舊或略過，絕不卡死馬達控制迴圈
            break;
        }
        uart_tx_ring[uart_tx_head] = data[i];
        uart_tx_head = next;
    }
}

static void UART_Queue_Printf(const char *fmt, ...) {
    char buf[192];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0) {
        size_t len = ((size_t)n < sizeof(buf)) ? (size_t)n : (sizeof(buf) - 1U);
        UART_Queue_Write(buf, len);
    }
}

static void Service_UART_Tx(void) {
    while (uart_tx_tail != uart_tx_head) {
        if ((huart2.Instance->SR & USART_SR_TXE) == 0U) {
            break;
        }
        huart2.Instance->DR = (uint8_t)uart_tx_ring[uart_tx_tail];
        uart_tx_tail = (uint16_t)((uart_tx_tail + 1U) % UART_TX_RING_SIZE);
    }
}

static void Flush_UART_Tx(uint32_t timeout_ms) {
    uint32_t start = HAL_GetTick();
    while (uart_tx_tail != uart_tx_head && (HAL_GetTick() - start) < timeout_ms) {
        Service_UART_Tx();
    }
}

static void Init_LD2_LED(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = LD2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

    // Nucleo-F446RE 板載 B1 (PC13) 已有外部上拉電阻、按下接地 (Active-Low)，
    // 於 USER CODE 區覆寫為 NOPULL 以避免內部下拉與外部上拉互相拉扯
    GPIO_InitStruct.Pin = B1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);
}

static float ClampFloat(float value, float minimum, float maximum) {
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float NormalizeAngle(float angle) {
    while (angle > PI_F) angle -= 2.0f * PI_F;
    while (angle < -PI_F) angle += 2.0f * PI_F;
    return angle;
}

static void ChassisPID_Init(ChassisPID *pid, float kp, float ki, float kd,
                            float integral_limit, float d_tau_s) {
    memset(pid, 0, sizeof(*pid));
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral_limit = integral_limit;
    pid->derivative_filter_tau_s = d_tau_s;
}

static void ChassisPID_Reset(ChassisPID *pid) {
    pid->integral = 0.0f;
    pid->derivative_filtered = 0.0f;
    pid->measurement_valid = 0U;
}

static void ChassisPID_Set_D_Tau(ChassisPID *pid, float d_tau_s) {
    if (d_tau_s < 0.0f || !isfinite(d_tau_s)) return;
    pid->derivative_filter_tau_s = d_tau_s;
    pid->derivative_filtered = 0.0f;
    pid->measurement_valid = 0U;
}

// 含回授微分一階指數低通濾波器 (EMA) 與條件抗飽和之位姿 PID
static float ChassisPID_Update(ChassisPID *pid, float error,
                               float measurement, float dt,
                               float output_limit, uint8_t is_angle) {
    if (dt <= 0.0f) return 0.0f;

    float measurement_rate = 0.0f;
    if (pid->measurement_valid) {
        float delta_meas = measurement - pid->prev_measurement;
        if (is_angle) {
            delta_meas = NormalizeAngle(delta_meas);
        }
        float raw_rate = delta_meas / dt;
        if (pid->derivative_filter_tau_s > 0.0f) {
            float alpha = 1.0f - expf(-dt / pid->derivative_filter_tau_s);
            pid->derivative_filtered += alpha * (raw_rate - pid->derivative_filtered);
        } else {
            pid->derivative_filtered = raw_rate;
        }
        measurement_rate = pid->derivative_filtered;
    } else {
        pid->measurement_valid = 1U;
        pid->derivative_filtered = 0.0f;
    }
    pid->prev_measurement = measurement;

    float candidate_integral = pid->integral + error * dt;
    candidate_integral = ClampFloat(candidate_integral,
                                    -pid->integral_limit,
                                    pid->integral_limit);

    float raw_output = pid->kp * error + pid->ki * candidate_integral -
                       pid->kd * measurement_rate;
    float output = ClampFloat(raw_output, -output_limit, output_limit);

    if (raw_output == output ||
        (raw_output > output_limit && error < 0.0f) ||
        (raw_output < -output_limit && error > 0.0f)) {
        pid->integral = candidate_integral;
    }
    return output;
}

static void Trapezoid_Init(TrapezoidProfile *prof, float distance_mm,
                           float cruise_speed_mm_s, float accel_mm_s2) {
    memset(prof, 0, sizeof(*prof));
    if (distance_mm <= 0.0f || cruise_speed_mm_s <= 0.0f || accel_mm_s2 <= 0.0f) {
        return;
    }

    prof->total_length_mm = distance_mm;
    prof->cruise_speed_mm_s = cruise_speed_mm_s;
    prof->accel_mm_s2 = accel_mm_s2;

    float ramp_dist = (cruise_speed_mm_s * cruise_speed_mm_s) / (2.0f * accel_mm_s2);
    if (2.0f * ramp_dist <= distance_mm) {
        prof->peak_speed_mm_s = cruise_speed_mm_s;
        prof->ramp_dist_mm = ramp_dist;
        prof->ramp_time_s = cruise_speed_mm_s / accel_mm_s2;
        prof->cruise_time_s = (distance_mm - 2.0f * ramp_dist) / cruise_speed_mm_s;
    } else {
        // 距離不足巡航時自動退化為對稱三角速度剖面
        prof->peak_speed_mm_s = sqrtf(accel_mm_s2 * distance_mm);
        prof->ramp_dist_mm = 0.5f * distance_mm;
        prof->ramp_time_s = prof->peak_speed_mm_s / accel_mm_s2;
        prof->cruise_time_s = 0.0f;
    }
    prof->total_time_s = 2.0f * prof->ramp_time_s + prof->cruise_time_s;
}

static void Trapezoid_Eval(const TrapezoidProfile *prof, float elapsed_s,
                           float *s_mm, float *v_mm_s, uint8_t *done) {
    if (elapsed_s <= 0.0f) {
        *s_mm = 0.0f;
        *v_mm_s = 0.0f;
        *done = 0U;
        return;
    }
    if (elapsed_s >= prof->total_time_s) {
        *s_mm = prof->total_length_mm;
        *v_mm_s = 0.0f;
        *done = 1U;
        return;
    }

    *done = 0U;
    if (elapsed_s < prof->ramp_time_s) {
        *s_mm = 0.5f * prof->accel_mm_s2 * elapsed_s * elapsed_s;
        *v_mm_s = prof->accel_mm_s2 * elapsed_s;
    } else if (elapsed_s < (prof->ramp_time_s + prof->cruise_time_s)) {
        float tc = elapsed_s - prof->ramp_time_s;
        *s_mm = prof->ramp_dist_mm + prof->peak_speed_mm_s * tc;
        *v_mm_s = prof->peak_speed_mm_s;
    } else {
        float rem = prof->total_time_s - elapsed_s;
        *s_mm = prof->total_length_mm - 0.5f * prof->accel_mm_s2 * rem * rem;
        *v_mm_s = prof->accel_mm_s2 * rem;
    }
}

static void ResetChassisOdometry(void) {
    odometry.x_mm = 0.0f;
    odometry.y_mm = 0.0f;
    odometry.heading_rad = 0.0f;
    Motor_Reset_Odom();
}

// 由 motor.c 單步無重疊原始脈衝增量進行非對稱底盤正運動學里程積分
static void UpdateChassisOdometry(void) {
    int32_t step_pulses[4];
    float wheel_delta_mm[4];
    const float wheel_circumference_mm = PI_F * WHEEL_DIAMETER_MM;

    Motor_Get_Step_Pulses(step_pulses);
    for (uint8_t wheel = 0U; wheel < 4U; wheel++) {
        wheel_delta_mm[wheel] = ((float)step_pulses[wheel] / ENCODER_PPR) *
                                wheel_circumference_mm;
    }

    // 輪序 FL(0), RL(1), FR(2), RR(3) 之最小平方偽逆正運動學 (前輪距 145mm, 後輪距 130mm, 軸距 120mm)
    float body_dx_mm = 0.25f * (wheel_delta_mm[0] + wheel_delta_mm[1] +
                                wheel_delta_mm[2] + wheel_delta_mm[3]);
    float body_dy_mm = -0.24271845f * wheel_delta_mm[0] +
                        0.25728155f * wheel_delta_mm[1] +
                        0.24271845f * wheel_delta_mm[2] -
                        0.25728155f * wheel_delta_mm[3];
    float delta_heading = -0.00194175f * wheel_delta_mm[0] -
                          0.00194175f * wheel_delta_mm[1] +
                          0.00194175f * wheel_delta_mm[2] +
                          0.00194175f * wheel_delta_mm[3];

    float midpoint_heading = odometry.heading_rad + 0.5f * delta_heading;
    odometry.x_mm += body_dx_mm * cosf(midpoint_heading) -
                     body_dy_mm * sinf(midpoint_heading);
    odometry.y_mm += body_dx_mm * sinf(midpoint_heading) +
                     body_dy_mm * cosf(midpoint_heading);
    odometry.heading_rad = NormalizeAngle(odometry.heading_rad + delta_heading);
}

// 偵測 B1 短按 (<1s)、長按 (>=1s) 與按下急停事件 (Active-Low：按下 = LOW, 放開 = HIGH)
static ButtonEvent Poll_Blue_Button(uint32_t now) {
    static uint8_t initialized = 0U;
    static uint8_t raw_state = 0U;
    static uint8_t stable_state = 0U;
    static uint8_t armed = 0U;
    static uint8_t ignore_release = 0U;
    static uint32_t raw_changed_at = 0U;
    static uint32_t press_started_at = 0U;

    uint8_t pressed = (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET) ? 1U : 0U;

    if (!initialized) {
        initialized = 1U;
        raw_state = pressed;
        stable_state = pressed;
        raw_changed_at = now;
        return BTN_EVENT_NONE;
    }

    if (pressed != raw_state) {
        raw_state = pressed;
        raw_changed_at = now;
    }

    if (!stable_state && !armed && (now - raw_changed_at) >= 50U) {
        armed = 1U;
    }

    if (stable_state && armed && !ignore_release && chassis_state == CHASSIS_STATE_IDLE) {
        if ((now - press_started_at) >= BUTTON_LONG_PRESS_MS) {
            button_hold_long_indicated = 1U;
        }
    }

    if (pressed != stable_state && (now - raw_changed_at) >= BUTTON_DEBOUNCE_MS) {
        stable_state = pressed;
        if (stable_state) {
            if (!armed) return BTN_EVENT_NONE;
            press_started_at = now;
            button_hold_long_indicated = 0U;
            // 倒數或運行期間一按下立即回報急停，並忽略此次放開事件避免誤重啟
            if (chassis_state != CHASSIS_STATE_IDLE) {
                ignore_release = 1U;
                return BTN_EVENT_PRESS_EDGE;
            }
            ignore_release = 0U;
        } else {
            button_hold_long_indicated = 0U;
            if (!armed) {
                armed = 1U;
                return BTN_EVENT_NONE;
            }
            if (ignore_release) {
                ignore_release = 0U;
                return BTN_EVENT_NONE;
            }
            if (chassis_state == CHASSIS_STATE_IDLE) {
                uint32_t held_ms = now - press_started_at;
                return (held_ms >= BUTTON_LONG_PRESS_MS)
                    ? BTN_EVENT_LONG_PRESS
                    : BTN_EVENT_SHORT_PRESS;
            }
        }
    }

    return BTN_EVENT_NONE;
}

static void Update_Status_LED(uint32_t now) {
    // 長按達 1 秒尚未放開時，綠燈恆亮提示「已選中圓形模式，可放開按鈕」
    if (chassis_state == CHASSIS_STATE_IDLE && button_hold_long_indicated) {
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
        return;
    }

    uint8_t led_on = 0U;
    switch (chassis_state) {
        case CHASSIS_STATE_IDLE:
            // 待機慢閃心跳 (每 2 秒亮 100 ms)
            led_on = ((now % 2000U) < 100U) ? 1U : 0U;
            break;
        case CHASSIS_STATE_COUNTDOWN:
            // 起跑前 0.8s 倒數快閃 (方形 200ms 週期、圓形 100ms 週期)
            if (active_mode == TRAJ_MODE_CIRCLE_CCW) {
                led_on = (((now - state_started_ms) / 50U) % 2U == 0U) ? 1U : 0U;
            } else {
                led_on = (((now - state_started_ms) / 100U) % 2U == 0U) ? 1U : 0U;
            }
            break;
        case CHASSIS_STATE_RUNNING:
            // 方形運行：2 Hz 穩定閃爍；圓形運行：5 Hz 快閃
            if (active_mode == TRAJ_MODE_CIRCLE_CCW) {
                led_on = ((now % 200U) < 100U) ? 1U : 0U;
            } else {
                led_on = ((now % 500U) < 250U) ? 1U : 0U;
            }
            break;
        case CHASSIS_STATE_BRAKING:
            led_on = 1U;
            break;
        default:
            led_on = 0U;
            break;
    }
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, led_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void ResetPoseControllers(uint8_t reset_heading) {
    ChassisPID_Reset(&position_x_pid);
    ChassisPID_Reset(&position_y_pid);
    if (reset_heading) {
        ChassisPID_Reset(&heading_pid);
    }
}

static void GetSquareCorner(uint8_t idx, float *x_mm, float *y_mm) {
    const float L = configured_square_side_mm;
    // 逆時針 105 cm 方形：
    // (0,0) --前進--> (L,0) --左移--> (L,+L) --後退--> (0,+L) --右移--> (0,0)
    switch (idx) {
        case 0U: *x_mm = 0.0f; *y_mm = 0.0f; break;
        case 1U: *x_mm =    L; *y_mm = 0.0f; break;
        case 2U: *x_mm =    L; *y_mm =    L; break;
        case 3U: *x_mm = 0.0f; *y_mm =    L; break;
        default: *x_mm = 0.0f; *y_mm = 0.0f; break;
    }
}

static void SetupSquareSegment(uint8_t seg_idx, uint32_t now) {
    segment_index = seg_idx;
    segment_started_ms = now;
    dwell_active = 0U;
    seg_start_x_mm = odometry.x_mm;
    seg_start_y_mm = odometry.y_mm;
    seg_start_heading_rad = odometry.heading_rad;
    ResetPoseControllers(0U);

#if SQUARE_USE_TURN_90
    if ((seg_idx % 2U) == 0U) {
        // 偶數段 (0,2,4,6)：純直行 105 cm
        Trapezoid_Init(&active_profile, configured_square_side_mm,
                       configured_square_speed_mm_s, SQUARE_ACCEL_MM_S2);
    } else {
        // 奇數段 (1,3,5,7)：原地逆時針旋轉 90 度 (rad)
        float target_turn_rad = (0.5f * PI_F) * configured_turn90_scale;
        Trapezoid_Init(&active_profile, target_turn_rad,
                       TURN_90_SPEED_RAD_S, TURN_90_ACCEL_RAD_S2);
    }
#else
    // 方案 A：Seg 0(前進) / Seg 2(後退) 用直行速度；Seg 1(左移) / Seg 3(右移) 用橫移速度
    float seg_speed = ((seg_idx == 1U) || (seg_idx == 3U))
        ? configured_strafe_speed_mm_s
        : configured_square_speed_mm_s;
    Trapezoid_Init(&active_profile, configured_square_side_mm,
                   seg_speed, SQUARE_ACCEL_MM_S2);
#endif
}

static void SetupCircleTrajectory(uint32_t now) {
    segment_index = 0U;
    segment_started_ms = now;
    dwell_active = 0U;
    circle_radial_err_sum_mm = 0.0f;
    circle_radial_err_max_mm = 0.0f;
    circle_radial_samples = 0U;
    ResetPoseControllers(1U);

    float circumference_mm = PI_F * configured_circle_diameter_mm;
    Trapezoid_Init(&active_profile, circumference_mm,
                   configured_circle_speed_mm_s, CIRCLE_ACCEL_MM_S2);
}

static void ScheduleTrajectoryStart(TrajectoryMode mode, uint32_t now) {
    Car_Stop();
    Motor_PID_Reset();
    active_mode = mode;
    chassis_state = CHASSIS_STATE_COUNTDOWN;
    state_started_ms = now;
    const char *mode_name = (mode == TRAJ_MODE_CIRCLE_CCW) ? "CIRCLE_CCW" : "SQUARE_CCW";
    float size_cm = (mode == TRAJ_MODE_CIRCLE_CCW)
        ? (configured_circle_diameter_mm * 0.1f)
        : (configured_square_side_mm * 0.1f);
    UART_Queue_Printf("#COUNTDOWN,%s,size_cm=%.1f,delay_ms=%u\r\n",
                      mode_name, size_cm, (unsigned int)PRESTART_COUNTDOWN_MS);
}

static void LaunchScheduledTrajectory(uint32_t now) {
    Car_Stop();
    Motor_PID_Reset();
    ResetChassisOdometry();
    ResetPoseControllers(1U);

    current_ref_x_mm = 0.0f;
    current_ref_y_mm = 0.0f;
    run_started_ms = now;
    last_control_ms = now;
    last_telemetry_ms = now;
    chassis_state = CHASSIS_STATE_RUNNING;

    if (active_mode == TRAJ_MODE_CIRCLE_CCW) {
        SetupCircleTrajectory(now);
        UART_Queue_Printf("#TRAJ_START,CIRCLE_CCW_NO_STRAFE,diameter_cm=%.1f,speed_cm_s=%.1f,"
                          "motor_kp=%.2f,wheel_d_tau=%.3f\r\n",
                          configured_circle_diameter_mm * 0.1f,
                          configured_circle_speed_mm_s * 0.1f,
                          Motor_PID_Get_Base_Kp(),
                          Motor_PID_Get_D_Filter_Tau());
    } else {
        SetupSquareSegment(0U, now);
        UART_Queue_Printf("#TRAJ_START,SQUARE_CCW,side_cm=%.1f,speed_cm_s=%.1f,"
                          "strafe_cm_s=%.1f,strafe_rear_scale=%.2f,motor_kp=%.2f\r\n",
                          configured_square_side_mm * 0.1f,
                          configured_square_speed_mm_s * 0.1f,
                          configured_strafe_speed_mm_s * 0.1f,
                          configured_strafe_rear_scale,
                          Motor_PID_Get_Base_Kp());
    }

    UART_Queue_Printf("#POSE,mode,t_ms,seg,ref_x_cm,ref_y_cm,x_cm,y_cm,heading_deg,"
                      "fl_target,fl_rpm,rl_target,rl_rpm,fr_target,fr_rpm,rr_target,rr_rpm\r\n");
}

static void EnterBrakingStop(const char *reason, uint32_t now) {
    strncpy(stop_reason_buf, reason, sizeof(stop_reason_buf) - 1U);
    stop_reason_buf[sizeof(stop_reason_buf) - 1U] = '\0';

    if (chassis_state == CHASSIS_STATE_RUNNING) {
        Car_Active_Brake(1000U);
        Motor_PID_Reset();
        chassis_state = CHASSIS_STATE_BRAKING;
        state_started_ms = now;
    } else {
        Car_Stop();
        Motor_PID_Reset();
        chassis_state = CHASSIS_STATE_IDLE;
        UART_Queue_Printf("#TRAJ_STOP,%s,CANCELLED\r\n", stop_reason_buf);
    }
}

static void FinalizeBrakingStop(uint32_t now) {
    Car_Stop();
    Motor_PID_Reset();
    chassis_state = CHASSIS_STATE_IDLE;

    const char *mode_name = (active_mode == TRAJ_MODE_CIRCLE_CCW) ? "CIRCLE_CCW" : "SQUARE_CCW";
    float closure_err_cm = hypotf(odometry.x_mm, odometry.y_mm) * 0.1f;
    float heading_deg = odometry.heading_rad * (180.0f / PI_F);
    uint32_t elapsed_ms = now - run_started_ms;

    if (active_mode == TRAJ_MODE_CIRCLE_CCW && circle_radial_samples > 0U) {
        float mean_rad_err_cm = (circle_radial_err_sum_mm / (float)circle_radial_samples) * 0.1f;
        float max_rad_err_cm = circle_radial_err_max_mm * 0.1f;
        UART_Queue_Printf("#TRAJ_STOP,%s,%s,t_ms=%lu,x_cm=%.2f,y_cm=%.2f,heading_deg=%.2f,"
                          "closure_err_cm=%.2f,radial_mae_cm=%.2f,radial_max_cm=%.2f\r\n",
                          mode_name, stop_reason_buf, (unsigned long)elapsed_ms,
                          odometry.x_mm * 0.1f, odometry.y_mm * 0.1f, heading_deg,
                          closure_err_cm, mean_rad_err_cm, max_rad_err_cm);
    } else {
        UART_Queue_Printf("#TRAJ_STOP,%s,%s,t_ms=%lu,x_cm=%.2f,y_cm=%.2f,heading_deg=%.2f,"
                          "closure_err_cm=%.2f\r\n",
                          mode_name, stop_reason_buf, (unsigned long)elapsed_ms,
                          odometry.x_mm * 0.1f, odometry.y_mm * 0.1f, heading_deg,
                          closure_err_cm);
    }
}

static void SetMecanumWheelTargets(float body_vx_mm_s,
                                   float body_vy_mm_s,
                                   float angular_rate_rad_s) {
    const float front_lever_mm = (WHEELBASE_MM + FRONT_TRACK_MM) * 0.5f;
    const float rear_lever_mm  = (WHEELBASE_MM + REAR_TRACK_MM) * 0.5f;
    // 僅對後輪橫移分量 (body_vy) 套用平衡係數，補償前後輪荷差異造成的後輪較快偏航
    const float rear_vy_mm_s   = body_vy_mm_s * configured_strafe_rear_scale;
    float wheel_linear_mm_s[4] = {
        body_vx_mm_s - body_vy_mm_s - front_lever_mm * angular_rate_rad_s, // FL
        body_vx_mm_s + rear_vy_mm_s - rear_lever_mm  * angular_rate_rad_s, // RL
        body_vx_mm_s + body_vy_mm_s + front_lever_mm * angular_rate_rad_s, // FR
        body_vx_mm_s - rear_vy_mm_s + rear_lever_mm  * angular_rate_rad_s  // RR
    };

    float wheel_rpm[4];
    float largest_rpm = 0.0f;
    const float rpm_per_mm_s = 60.0f / (PI_F * WHEEL_DIAMETER_MM);

    for (uint8_t wheel = 0U; wheel < 4U; wheel++) {
        wheel_rpm[wheel] = wheel_linear_mm_s[wheel] * rpm_per_mm_s;
        if (fabsf(wheel_rpm[wheel]) > largest_rpm) {
            largest_rpm = fabsf(wheel_rpm[wheel]);
        }
    }

    // 超出單輪轉速上限時四輪同比例縮小，保持合成平移與角速度比例不變
    if (largest_rpm > MAX_WHEEL_RPM) {
        float scale = MAX_WHEEL_RPM / largest_rpm;
        for (uint8_t wheel = 0U; wheel < 4U; wheel++) {
            wheel_rpm[wheel] *= scale;
        }
    }
    Car_Set_Target_RPM(wheel_rpm[0], wheel_rpm[1], wheel_rpm[2], wheel_rpm[3]);
}

// 統一世界座標前饋速度 + 位姿回授 PID -> 車體座標逆運動學
static void TrackWorldReferencePose(float ref_x_mm, float ref_y_mm,
                                    float ff_vx_mm_s, float ff_vy_mm_s,
                                    uint8_t profile_done, float dt) {
    current_ref_x_mm = ref_x_mm;
    current_ref_y_mm = ref_y_mm;

    float error_x = ref_x_mm - odometry.x_mm;
    float error_y = ref_y_mm - odometry.y_mm;
    float dist_err = hypotf(error_x, error_y);
    float heading_error = NormalizeAngle(-odometry.heading_rad);

    float fb_vx = ChassisPID_Update(&position_x_pid, error_x, odometry.x_mm,
                                    dt, POS_CORRECTION_LIMIT_MM_S, 0U);
    float fb_vy = ChassisPID_Update(&position_y_pid, error_y, odometry.y_mm,
                                    dt, POS_CORRECTION_LIMIT_MM_S, 0U);

    float world_vx = ff_vx_mm_s + fb_vx;
    float world_vy = ff_vy_mm_s + fb_vy;

    // 僅在梯形剖面已走完、進入終點微調且尚未進入容差圈時，提供 2D 同向最小啟動速度克服靜摩擦
    if (profile_done) {
        if (dist_err <= POSITION_TOLERANCE_MM) {
            world_vx = 0.0f;
            world_vy = 0.0f;
        } else {
            float cmd_speed = hypotf(world_vx, world_vy);
            if (cmd_speed < MIN_SETTLE_SPEED_MM_S && dist_err > 1e-3f) {
                world_vx = (error_x / dist_err) * MIN_SETTLE_SPEED_MM_S;
                world_vy = (error_y / dist_err) * MIN_SETTLE_SPEED_MM_S;
            }
        }
    }

    float total_speed = hypotf(world_vx, world_vy);
    if (total_speed > MAX_TOTAL_SPEED_MM_S) {
        float scale = MAX_TOTAL_SPEED_MM_S / total_speed;
        world_vx *= scale;
        world_vy *= scale;
    }

    float angular_rate = ChassisPID_Update(&heading_pid, heading_error,
                                           odometry.heading_rad, dt,
                                           MAX_ANGULAR_SPEED_RAD_S, 1U);
    if (profile_done && dist_err <= POSITION_TOLERANCE_MM &&
        fabsf(heading_error) <= HEADING_TOLERANCE_RAD) {
        angular_rate = 0.0f;
    }

    float cosine = cosf(odometry.heading_rad);
    float sine   = sinf(odometry.heading_rad);
    float body_vx =  cosine * world_vx + sine * world_vy;
    float body_vy = -sine   * world_vx + cosine * world_vy;
    SetMecanumWheelTargets(body_vx, body_vy, angular_rate);
}

static uint8_t CheckSegmentSettled(float target_x_mm, float target_y_mm,
                                   uint8_t profile_done, float elapsed_s,
                                   uint32_t now, uint8_t *timed_out) {
    *timed_out = 0U;
    if (!profile_done) {
        dwell_active = 0U;
        return 0U;
    }

    float dist_err = hypotf(target_x_mm - odometry.x_mm, target_y_mm - odometry.y_mm);
    float heading_err = fabsf(NormalizeAngle(-odometry.heading_rad));

    if (dist_err <= POSITION_TOLERANCE_MM && heading_err <= HEADING_TOLERANCE_RAD) {
        Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
        if (!dwell_active) {
            dwell_active = 1U;
            dwell_started_ms = now;
        } else if ((now - dwell_started_ms) >= CORNER_DWELL_MS) {
            dwell_active = 0U;
            return 1U;
        }
    } else {
        dwell_active = 0U;
    }

    float settle_over_ms = (elapsed_s - active_profile.total_time_s) * 1000.0f;
    if (settle_over_ms >= (float)SEGMENT_SETTLE_TIMEOUT_MS) {
        dwell_active = 0U;
        *timed_out = 1U;
        return 1U;
    }
    return 0U;
}

static void UpdateSquareTrajectory(float dt, uint32_t now) {
#if SQUARE_USE_TURN_90
    (void)dt;
    if (segment_index >= 8U) {
        EnterBrakingStop("COMPLETE", now);
        return;
    }

    float elapsed_s = (float)(now - segment_started_ms) * 0.001f;
    float s_val = 0.0f, v_val = 0.0f;
    uint8_t profile_done = 0U;
    Trapezoid_Eval(&active_profile, elapsed_s, &s_val, &v_val, &profile_done);

    if ((segment_index % 2U) == 0U) {
        // 偶數段：沿 seg_start_heading_rad 純直行 105 cm (嚴格不橫移 body_vy = 0)
        float cos_h = cosf(seg_start_heading_rad);
        float sin_h = sinf(seg_start_heading_rad);
        float ref_x = seg_start_x_mm + s_val * cos_h;
        float ref_y = seg_start_y_mm + s_val * sin_h;
        current_ref_x_mm = ref_x;
        current_ref_y_mm = ref_y;

        float err_x = ref_x - odometry.x_mm;
        float err_y = ref_y - odometry.y_mm;
        float cos_cur = cosf(odometry.heading_rad);
        float sin_cur = sinf(odometry.heading_rad);
        float e_along =  cos_cur * err_x + sin_cur * err_y;
        float e_cross = -sin_cur * err_x + cos_cur * err_y;
        float e_heading = NormalizeAngle(seg_start_heading_rad - odometry.heading_rad);

        float body_vx = 0.0f;
        float angular_rate = 0.0f;
        if (!profile_done) {
            body_vx = ClampFloat(v_val + CIRCLE_ALONG_KP * e_along,
                                 0.0f, MAX_TOTAL_SPEED_MM_S);
            angular_rate = ClampFloat(HEADING_KP * e_heading + CIRCLE_CROSS_KP * e_cross,
                                      -MAX_ANGULAR_SPEED_RAD_S, MAX_ANGULAR_SPEED_RAD_S);
        } else {
            if (fabsf(e_along) > POSITION_TOLERANCE_MM) {
                body_vx = ClampFloat(CIRCLE_ALONG_KP * e_along,
                                     -POS_CORRECTION_LIMIT_MM_S, POS_CORRECTION_LIMIT_MM_S);
                if (fabsf(body_vx) < MIN_SETTLE_SPEED_MM_S) {
                    body_vx = (e_along >= 0.0f) ? MIN_SETTLE_SPEED_MM_S : -MIN_SETTLE_SPEED_MM_S;
                }
            }
            if (fabsf(e_heading) > HEADING_TOLERANCE_RAD) {
                angular_rate = ClampFloat(HEADING_KP * e_heading,
                                          -MAX_ANGULAR_SPEED_RAD_S, MAX_ANGULAR_SPEED_RAD_S);
            }
        }

        SetMecanumWheelTargets(body_vx, 0.0f, angular_rate);

        if (profile_done) {
            uint8_t settled = (fabsf(e_along) <= POSITION_TOLERANCE_MM &&
                               fabsf(e_heading) <= HEADING_TOLERANCE_RAD) ? 1U : 0U;
            uint8_t advance = 0U;
            uint8_t timed_out = 0U;
            if (settled) {
                Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
                if (!dwell_active) {
                    dwell_active = 1U;
                    dwell_started_ms = now;
                } else if ((now - dwell_started_ms) >= 20U) {
                    dwell_active = 0U;
                    advance = 1U;
                }
            } else {
                dwell_active = 0U;
            }
            if (((elapsed_s - active_profile.total_time_s) * 1000.0f) >= 120.0f) {
                dwell_active = 0U;
                timed_out = 1U;
                advance = 1U;
            }
            if (advance) {
                UART_Queue_Printf("#SIDE_DONE,%u,%s,x_cm=%.2f,y_cm=%.2f,heading_deg=%.2f\r\n",
                                  (unsigned int)(segment_index / 2U + 1U),
                                  timed_out ? "TIMEOUT" : "OK",
                                  odometry.x_mm * 0.1f, odometry.y_mm * 0.1f,
                                  odometry.heading_rad * (180.0f / PI_F));
                SetupSquareSegment((uint8_t)(segment_index + 1U), now);
            }
        }
    } else {
        // 奇數段：原地逆時針轉 90 度 (body_vx = 0, body_vy = 0)
        current_ref_x_mm = seg_start_x_mm;
        current_ref_y_mm = seg_start_y_mm;

        float turned_rad = NormalizeAngle(odometry.heading_rad - seg_start_heading_rad);
        float e_theta = s_val - turned_rad;
        float angular_rate = 0.0f;

        if (!profile_done) {
            angular_rate = ClampFloat(v_val + TURN_90_KP * e_theta,
                                      -CIRCLE_MAX_OMEGA_RAD_S, CIRCLE_MAX_OMEGA_RAD_S);
        } else if (fabsf(e_theta) > TURN_90_TOLERANCE_RAD) {
            angular_rate = ClampFloat(TURN_90_KP * e_theta,
                                      -MAX_ANGULAR_SPEED_RAD_S, MAX_ANGULAR_SPEED_RAD_S);
            if (fabsf(angular_rate) < TURN_90_MIN_OMEGA_RAD_S) {
                angular_rate = (e_theta >= 0.0f) ? TURN_90_MIN_OMEGA_RAD_S : -TURN_90_MIN_OMEGA_RAD_S;
            }
        }

        SetMecanumWheelTargets(0.0f, 0.0f, angular_rate);

        if (profile_done) {
            uint8_t settled = (fabsf(e_theta) <= TURN_90_TOLERANCE_RAD) ? 1U : 0U;
            uint8_t advance = 0U;
            uint8_t timed_out = 0U;
            if (settled) {
                Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
                dwell_active = 0U;
                advance = 1U;
            } else {
                dwell_active = 0U;
            }
            if (((elapsed_s - active_profile.total_time_s) * 1000.0f) >= 80.0f) {
                dwell_active = 0U;
                timed_out = 1U;
                advance = 1U;
            }
            if (advance) {
                uint8_t next_seg = (uint8_t)(segment_index + 1U);
                UART_Queue_Printf("#TURN90_DONE,%u,%s,heading_deg=%.2f\r\n",
                                  (unsigned int)(segment_index / 2U + 1U),
                                  timed_out ? "TIMEOUT" : "OK",
                                  odometry.heading_rad * (180.0f / PI_F));
                if (next_seg >= 8U) {
                    EnterBrakingStop("COMPLETE", now);
                } else {
                    SetupSquareSegment(next_seg, now);
                }
            }
        }
    }
#else
    if (segment_index >= 4U) {
        EnterBrakingStop("COMPLETE", now);
        return;
    }

    float start_x, start_y, end_x, end_y;
    GetSquareCorner(segment_index, &start_x, &start_y);
    GetSquareCorner((uint8_t)(segment_index + 1U), &end_x, &end_y);

    float dx = end_x - start_x;
    float dy = end_y - start_y;
    float seg_len = hypotf(dx, dy);
    float ux = (seg_len > 1e-3f) ? (dx / seg_len) : 1.0f;
    float uy = (seg_len > 1e-3f) ? (dy / seg_len) : 0.0f;

    float elapsed_s = (float)(now - segment_started_ms) * 0.001f;
    float s_mm = 0.0f, v_mm_s = 0.0f;
    uint8_t profile_done = 0U;
    Trapezoid_Eval(&active_profile, elapsed_s, &s_mm, &v_mm_s, &profile_done);

    float ref_x = start_x + s_mm * ux;
    float ref_y = start_y + s_mm * uy;
    float ff_vx = v_mm_s * ux;
    float ff_vy = v_mm_s * uy;

    TrackWorldReferencePose(ref_x, ref_y, ff_vx, ff_vy, profile_done, dt);

    uint8_t timed_out = 0U;
    if (CheckSegmentSettled(end_x, end_y, profile_done, elapsed_s, now, &timed_out)) {
        uint8_t finished_corner = (uint8_t)(segment_index + 1U);
        UART_Queue_Printf("#WAYPOINT,%u,%s,x_cm=%.2f,y_cm=%.2f,heading_deg=%.2f\r\n",
                          (unsigned int)finished_corner,
                          timed_out ? "SETTLE_TIMEOUT" : "OK",
                          odometry.x_mm * 0.1f, odometry.y_mm * 0.1f,
                          odometry.heading_rad * (180.0f / PI_F));
        if (finished_corner >= 4U) {
            EnterBrakingStop("COMPLETE", now);
        } else {
            SetupSquareSegment(finished_corner, now);
        }
    }
#endif
}

static void UpdateCircleTrajectory(float dt, uint32_t now) {
    (void)dt;
    const float radius_mm = 0.5f * configured_circle_diameter_mm;
    float elapsed_s = (float)(now - segment_started_ms) * 0.001f;
    float s_mm = 0.0f, v_mm_s = 0.0f;
    uint8_t profile_done = 0U;
    Trapezoid_Eval(&active_profile, elapsed_s, &s_mm, &v_mm_s, &profile_done);

    // 逆時針直徑 50 cm 圓形 (純前向+轉向，不使用橫移 body_vy = 0)：
    // 圓心位於左側 (0, +R)，由 (0,0) 朝 +X 前進出發向左繞行一圈回 (0,0)
    float phi = (radius_mm > 1e-3f) ? (s_mm / radius_mm) : 0.0f;
    float ref_x = 0.0f;
    float ref_y = 0.0f;
    float ref_heading = 0.0f;
    float ff_vx = 0.0f;
    float ff_omega = 0.0f;

    if (!profile_done) {
        ref_x = radius_mm * sinf(phi);
        ref_y = radius_mm * (1.0f - cosf(phi));
        ref_heading = NormalizeAngle(phi);
        ff_vx = v_mm_s;
        ff_omega = (radius_mm > 1e-3f) ? (v_mm_s / radius_mm) : 0.0f;

        // 累積相對預定圓心 (0, +R) 的徑向誤差
        float actual_r = hypotf(odometry.x_mm, odometry.y_mm - radius_mm);
        float radial_err = fabsf(actual_r - radius_mm);
        circle_radial_err_sum_mm += radial_err;
        if (radial_err > circle_radial_err_max_mm) {
            circle_radial_err_max_mm = radial_err;
        }
        circle_radial_samples++;
    }

    current_ref_x_mm = ref_x;
    current_ref_y_mm = ref_y;

    // 進度分段標記 (0..3 對應四個象限)
    uint8_t quadrant = (uint8_t)(phi / (0.5f * PI_F));
    if (quadrant > 4U) quadrant = 4U;
    segment_index = quadrant;

    // 將世界座標誤差投影到車體座標 (e_along: 前後誤差, e_cross: 左右偏離誤差)
    float err_x = ref_x - odometry.x_mm;
    float err_y = ref_y - odometry.y_mm;
    float cosine = cosf(odometry.heading_rad);
    float sine   = sinf(odometry.heading_rad);
    float e_along =  cosine * err_x + sine * err_y;
    float e_cross = -sine   * err_x + cosine * err_y;
    float e_heading = NormalizeAngle(ref_heading - odometry.heading_rad);

    float body_vx = 0.0f;
    float angular_rate = 0.0f;

    if (!profile_done) {
        body_vx = ClampFloat(ff_vx + CIRCLE_ALONG_KP * e_along,
                             0.0f, MAX_TOTAL_SPEED_MM_S);
        angular_rate = ClampFloat(ff_omega + CIRCLE_HEADING_KP * e_heading +
                                  CIRCLE_CROSS_KP * e_cross,
                                  -CIRCLE_MAX_OMEGA_RAD_S, CIRCLE_MAX_OMEGA_RAD_S);
    } else {
        // 終點收斂：僅修正前後與航向誤差，嚴格不橫移
        if (fabsf(e_along) > POSITION_TOLERANCE_MM) {
            body_vx = ClampFloat(CIRCLE_ALONG_KP * e_along,
                                 -POS_CORRECTION_LIMIT_MM_S, POS_CORRECTION_LIMIT_MM_S);
            if (fabsf(body_vx) < MIN_SETTLE_SPEED_MM_S) {
                body_vx = (e_along >= 0.0f) ? MIN_SETTLE_SPEED_MM_S : -MIN_SETTLE_SPEED_MM_S;
            }
        }
        if (fabsf(e_heading) > HEADING_TOLERANCE_RAD) {
            angular_rate = ClampFloat(CIRCLE_HEADING_KP * e_heading,
                                      -MAX_ANGULAR_SPEED_RAD_S, MAX_ANGULAR_SPEED_RAD_S);
        }
    }

    // 圓形模式嚴格不使用橫移 (body_vy = 0.0f)
    SetMecanumWheelTargets(body_vx, 0.0f, angular_rate);

    if (profile_done) {
        uint8_t settled = (fabsf(e_along) <= POSITION_TOLERANCE_MM &&
                           fabsf(e_heading) <= HEADING_TOLERANCE_RAD) ? 1U : 0U;
        if (settled) {
            Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
            if (!dwell_active) {
                dwell_active = 1U;
                dwell_started_ms = now;
            } else if ((now - dwell_started_ms) >= CORNER_DWELL_MS) {
                dwell_active = 0U;
                EnterBrakingStop("COMPLETE", now);
                return;
            }
        } else {
            dwell_active = 0U;
        }

        float settle_over_ms = (elapsed_s - active_profile.total_time_s) * 1000.0f;
        if (settle_over_ms >= (float)SEGMENT_SETTLE_TIMEOUT_MS) {
            dwell_active = 0U;
            EnterBrakingStop("COMPLETE_SETTLE_TIMEOUT", now);
        }
    }
}

static void PrintTrajectoryTelemetry(uint32_t now) {
    const char *mode_tag = (active_mode == TRAJ_MODE_CIRCLE_CCW) ? "CIR" : "SQR";
    UART_Queue_Printf("#POSE,%s,%lu,%u,%.2f,%.2f,%.2f,%.2f,%.2f,"
                      "%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\r\n",
                      mode_tag,
                      (unsigned long)(now - run_started_ms),
                      (unsigned int)segment_index,
                      current_ref_x_mm * 0.1f, current_ref_y_mm * 0.1f,
                      odometry.x_mm * 0.1f, odometry.y_mm * 0.1f,
                      odometry.heading_rad * (180.0f / PI_F),
                      Motor_Get_Target_RPM(1U), Motor_Get_Wheel_RPM(1U),
                      Motor_Get_Target_RPM(2U), Motor_Get_Wheel_RPM(2U),
                      Motor_Get_Target_RPM(3U), Motor_Get_Wheel_RPM(3U),
                      Motor_Get_Target_RPM(4U), Motor_Get_Wheel_RPM(4U));
}

static void PrintChassisConfig(void) {
    UART_Queue_Printf("#CONFIG,SQUARE_CM=%.1f,CIRCLE_DIAM_CM=%.1f,"
                      "SQ_SPEED_CM_S=%.1f,STRAFE_CM_S=%.1f,STRAFE_REAR_SCALE=%.2f,"
                      "CIR_SPEED_CM_S=%.1f,MOTOR_KP=%.2f,WHEEL_D_TAU_S=%.3f\r\n",
                      configured_square_side_mm * 0.1f,
                      configured_circle_diameter_mm * 0.1f,
                      configured_square_speed_mm_s * 0.1f,
                      configured_strafe_speed_mm_s * 0.1f,
                      configured_strafe_rear_scale,
                      configured_circle_speed_mm_s * 0.1f,
                      Motor_PID_Get_Base_Kp(),
                      Motor_PID_Get_D_Filter_Tau());
}

// 支援透過 USART2 輸入指令啟動方形／圓形、急停或線上微調尺寸／速度／濾波參數
static void Poll_UART_Command(uint32_t now) {
    static char cmd[96];
    static uint8_t used = 0U;

    uint32_t sr = huart2.Instance->SR;
    if ((sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE)) != 0U) {
        (void)huart2.Instance->DR;
    }

    while ((huart2.Instance->SR & USART_SR_RXNE) != 0U) {
        uint8_t byte = (uint8_t)(huart2.Instance->DR & 0xFFU);
        if (byte == '\r') continue;
        if (byte == '\n') {
            cmd[used] = '\0';
            used = 0U;

            if (strcmp(cmd, "SQUARE") == 0) {
                if (chassis_state == CHASSIS_STATE_IDLE) {
                    ScheduleTrajectoryStart(TRAJ_MODE_SQUARE_CCW, now);
                } else {
                    UART_Queue_Printf("#CMD_ERR,BUSY\r\n");
                }
            } else if (strcmp(cmd, "CIRCLE") == 0) {
                if (chassis_state == CHASSIS_STATE_IDLE) {
                    ScheduleTrajectoryStart(TRAJ_MODE_CIRCLE_CCW, now);
                } else {
                    UART_Queue_Printf("#CMD_ERR,BUSY\r\n");
                }
            } else if (strcmp(cmd, "STOP") == 0) {
                if (chassis_state != CHASSIS_STATE_IDLE) {
                    EnterBrakingStop("UART_STOP", now);
                } else {
                    Car_Stop();
                    UART_Queue_Printf("#CMD_OK,ALREADY_IDLE\r\n");
                }
            } else if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "GET_CONFIG") == 0) {
                PrintChassisConfig();
            } else if (strncmp(cmd, "SET_SQUARE_CM,", 14U) == 0) {
                float cm = 0.0f;
                char extra;
                if (chassis_state != CHASSIS_STATE_IDLE) {
                    UART_Queue_Printf("#CMD_ERR,BUSY\r\n");
                } else if (sscanf(cmd + 14U, "%f%c", &cm, &extra) == 1 &&
                           isfinite(cm) && cm >= 20.0f && cm <= 300.0f) {
                    configured_square_side_mm = cm * 10.0f;
                    UART_Queue_Printf("#CMD_OK,SQUARE_CM,%.1f\r\n", cm);
                } else {
                    UART_Queue_Printf("#CMD_ERR,RANGE_20_300\r\n");
                }
            } else if (strncmp(cmd, "SET_CIRCLE_CM,", 14U) == 0) {
                float cm = 0.0f;
                char extra;
                if (chassis_state != CHASSIS_STATE_IDLE) {
                    UART_Queue_Printf("#CMD_ERR,BUSY\r\n");
                } else if (sscanf(cmd + 14U, "%f%c", &cm, &extra) == 1 &&
                           isfinite(cm) && cm >= 20.0f && cm <= 200.0f) {
                    configured_circle_diameter_mm = cm * 10.0f;
                    UART_Queue_Printf("#CMD_OK,CIRCLE_DIAM_CM,%.1f\r\n", cm);
                } else {
                    UART_Queue_Printf("#CMD_ERR,RANGE_20_200\r\n");
                }
            } else if (strncmp(cmd, "SET_SPEED,", 10U) == 0) {
                float sq_v = 0.0f, cir_v = 0.0f;
                char extra;
                if (chassis_state != CHASSIS_STATE_IDLE) {
                    UART_Queue_Printf("#CMD_ERR,BUSY\r\n");
                } else if (sscanf(cmd + 10U, "%f,%f%c", &sq_v, &cir_v, &extra) == 2 &&
                           isfinite(sq_v) && isfinite(cir_v) &&
                           sq_v >= 40.0f && sq_v <= 240.0f &&
                           cir_v >= 40.0f && cir_v <= 220.0f) {
                    configured_square_speed_mm_s = sq_v;
                    configured_circle_speed_mm_s = cir_v;
                    UART_Queue_Printf("#CMD_OK,SPEED_MM_S,%.1f,%.1f\r\n", sq_v, cir_v);
                } else {
                    UART_Queue_Printf("#CMD_ERR,SPEED_RANGE\r\n");
                }
            } else if (strncmp(cmd, "SET_MOTOR_KP,", 13U) == 0) {
                float kp = 0.0f;
                char extra;
                if (chassis_state != CHASSIS_STATE_IDLE) {
                    UART_Queue_Printf("#CMD_ERR,BUSY\r\n");
                } else if (sscanf(cmd + 13U, "%f%c", &kp, &extra) == 1 &&
                           isfinite(kp) && kp >= 0.0f && kp <= 40.0f) {
                    Motor_PID_Set_Base_Kp(kp);
                    UART_Queue_Printf("#CMD_OK,MOTOR_KP,%.2f\r\n", Motor_PID_Get_Base_Kp());
                } else {
                    UART_Queue_Printf("#CMD_ERR,KP_RANGE\r\n");
                }
            } else if (strncmp(cmd, "SET_STRAFE_TRIM,", 16U) == 0) {
                float scale = 0.0f;
                char extra;
                if (chassis_state != CHASSIS_STATE_IDLE) {
                    UART_Queue_Printf("#CMD_ERR,BUSY\r\n");
                } else if (sscanf(cmd + 16U, "%f%c", &scale, &extra) == 1 &&
                           isfinite(scale) && scale >= 0.50f && scale <= 1.30f) {
                    configured_strafe_rear_scale = scale;
                    UART_Queue_Printf("#CMD_OK,STRAFE_REAR_SCALE,%.2f\r\n", scale);
                } else {
                    UART_Queue_Printf("#CMD_ERR,SCALE_0.5_1.3\r\n");
                }
            } else if (strncmp(cmd, "SET_TURN90_SCALE,", 17U) == 0) {
                float scale = 0.0f;
                char extra;
                if (chassis_state != CHASSIS_STATE_IDLE) {
                    UART_Queue_Printf("#CMD_ERR,BUSY\r\n");
                } else if (sscanf(cmd + 17U, "%f%c", &scale, &extra) == 1 &&
                           isfinite(scale) && scale >= 0.70f && scale <= 1.40f) {
                    configured_turn90_scale = scale;
                    UART_Queue_Printf("#CMD_OK,TURN90_SCALE,%.3f\r\n", scale);
                } else {
                    UART_Queue_Printf("#CMD_ERR,SCALE_0.7_1.4\r\n");
                }
            } else if (strncmp(cmd, "SET_D_TAU,", 10U) == 0) {
                float w_tau = 0.0f, p_tau = 0.0f;
                char extra;
                if (chassis_state != CHASSIS_STATE_IDLE) {
                    UART_Queue_Printf("#CMD_ERR,BUSY\r\n");
                } else if (sscanf(cmd + 10U, "%f,%f%c", &w_tau, &p_tau, &extra) == 2 &&
                           isfinite(w_tau) && isfinite(p_tau) &&
                           w_tau >= 0.0f && w_tau <= 0.5f &&
                           p_tau >= 0.0f && p_tau <= 0.5f) {
                    Motor_PID_Set_D_Filter_Tau(w_tau);
                    configured_pose_d_tau_s = p_tau;
                    ChassisPID_Set_D_Tau(&position_x_pid, p_tau);
                    ChassisPID_Set_D_Tau(&position_y_pid, p_tau);
                    ChassisPID_Set_D_Tau(&heading_pid, p_tau);
                    UART_Queue_Printf("#CMD_OK,D_TAU,%.3f,%.3f\r\n", w_tau, p_tau);
                } else {
                    UART_Queue_Printf("#CMD_ERR,TAU_RANGE_0_0.5\r\n");
                }
            } else if (cmd[0] != '\0') {
                UART_Queue_Printf("#CMD_ERR,UNKNOWN\r\n");
            }
            continue;
        }

        if (used < (sizeof(cmd) - 1U)) {
            cmd[used++] = (char)byte;
        } else {
            used = 0U;
        }
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  Init_LD2_LED();

  // 啟用 TIM2~TIM5 編碼器硬體數位濾波器 (不修改 .ioc 與 MX_TIMx_Init)
  Motor_Encoder_HW_Filter_Init();

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL); // FL
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL); // RL
  HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL); // FR
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); // RR

  Motor_PID_Init(EXPERIMENT_MOTOR_KP, EXPERIMENT_MOTOR_KI, EXPERIMENT_MOTOR_KD);
  Motor_PID_Set_D_Filter_Tau(WHEEL_D_FILTER_TAU_S);

  ChassisPID_Init(&position_x_pid, POSITION_KP, POSITION_KI,
                  POSITION_KD, POSITION_I_LIMIT, configured_pose_d_tau_s);
  ChassisPID_Init(&position_y_pid, POSITION_KP, POSITION_KI,
                  POSITION_KD, POSITION_I_LIMIT, configured_pose_d_tau_s);
  ChassisPID_Init(&heading_pid, HEADING_KP, HEADING_KI,
                  HEADING_KD, HEADING_I_LIMIT, configured_pose_d_tau_s);
  Car_Stop();

  UART_Queue_Printf("#READY,PURE_CHASSIS,SENSORS=NONE,B1_SHORT=SQUARE_105CM_CCW,"
                    "B1_LONG_1S=CIRCLE_50CM_CCW_NO_STRAFE\r\n");
  PrintChassisConfig();
  Flush_UART_Tx(50U);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      uint32_t now = HAL_GetTick();
      Service_UART_Tx();
      Poll_UART_Command(now);

      ButtonEvent btn = Poll_Blue_Button(now);
      if (btn == BTN_EVENT_SHORT_PRESS) {
          ScheduleTrajectoryStart(TRAJ_MODE_SQUARE_CCW, now);
      } else if (btn == BTN_EVENT_LONG_PRESS) {
          ScheduleTrajectoryStart(TRAJ_MODE_CIRCLE_CCW, now);
      } else if (btn == BTN_EVENT_PRESS_EDGE) {
          EnterBrakingStop("USER_STOP", now);
      }

      Update_Status_LED(now);

      if (chassis_state == CHASSIS_STATE_IDLE) {
          continue;
      }

      if (chassis_state == CHASSIS_STATE_COUNTDOWN) {
          Car_Stop();
          if ((now - state_started_ms) >= PRESTART_COUNTDOWN_MS) {
              LaunchScheduledTrajectory(now);
          }
          continue;
      }

      if (chassis_state == CHASSIS_STATE_BRAKING) {
          if ((now - state_started_ms) >= ACTIVE_BRAKE_MS) {
              FinalizeBrakingStop(now);
          }
          continue;
      }

      // CHASSIS_STATE_RUNNING: 100 Hz 閉迴圈軌跡與輪速控制
      if ((now - run_started_ms) >= RUN_TIMEOUT_MS) {
          EnterBrakingStop("TIMEOUT", now);
          continue;
      }

      if ((now - last_control_ms) < CONTROL_INTERVAL_MS) {
          continue;
      }

      float dt = (float)(now - last_control_ms) * 0.001f;
      last_control_ms = now;
      if (dt <= 0.0f || dt > 0.05f) {
          dt = (float)CONTROL_INTERVAL_MS * 0.001f;
      }

      // 100 Hz 零延遲因果控制鏈：
      // (1) 單次擷取硬體編碼器與滑動窗轉速 -> (2) 正運動學更新當下位姿里程計 ->
      // (3) 梯形軌跡前饋 + 位姿回授 PID 解算四輪目標 RPM -> (4) 內環速度 PID 立即輸出 PWM
      Motor_Sample_Encoders(dt);
      UpdateChassisOdometry();

      if (active_mode == TRAJ_MODE_CIRCLE_CCW) {
          UpdateCircleTrajectory(dt, now);
      } else {
          UpdateSquareTrajectory(dt, now);
      }

      if (chassis_state == CHASSIS_STATE_RUNNING) {
          Motor_Apply_Speed_PID(dt);

          if ((now - last_telemetry_ms) >= TELEMETRY_INTERVAL_MS) {
              last_telemetry_ms = now;
              PrintTrajectoryTelemetry(now);
          }
      }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function (4 路馬達 PWM)
  */
static void MX_TIM1_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK) Error_Handler();
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) Error_Handler();
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) Error_Handler();
  HAL_TIM_MspPostInit(&htim1);
}

/**
  * @brief TIM2 Initialization Function (左前輪 FL 編碼器)
  */
static void MX_TIM2_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) Error_Handler();
}

/**
  * @brief TIM3 Initialization Function (右後輪 RR 編碼器)
  */
static void MX_TIM3_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();
}

/**
  * @brief TIM4 Initialization Function (左後輪 RL 編碼器)
  */
static void MX_TIM4_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK) Error_Handler();
}

/**
  * @brief TIM5 Initialization Function (右前輪 FR 編碼器)
  */
static void MX_TIM5_Init(void)
{
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 65535;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK) Error_Handler();
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK) Error_Handler();
}

/**
  * @brief USART2 Initialization Function
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);

  /* 馬達方向 (PC0~PC3, PC8, PC9) */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                       |GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* 板載 B1 (PC13) 為高電位有效；用下拉固定未按下時為低電位。 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* 馬達方向 (PB8, PB9) */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
