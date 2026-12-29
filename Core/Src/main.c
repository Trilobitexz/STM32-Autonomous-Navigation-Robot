/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 麥克納姆輪循跡避障自走車主程式 (串級 PID + 90度優化 + 急停 + 超音波)
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "sensor.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// --- 0. 競賽模式開關 ---
// 1: 競賽模式 (不限 30 秒、不因 Flash 紀錄鎖車、B1 隨時可啟動/急停，適合比賽現場)
// 0: 實驗記錄模式 (執行 30 秒後寫入 Flash Sector 7 供 MATLAB 下載)
#define COMPETITION_MODE         1

// --- 1. 感測器極性設定 ---
// 1: Read_Track_Sensor() 回傳「黑線=0、白底=1」
// 0: 若 sensor.c 內部已反相成「黑線=1、白底=0」，請改為 0
#define TRACK_BLACK_IS_ZERO      1

// --- 2. 速度與控制週期設定 ---
#define BASE_RPM                 245.0f  // 競賽全速直行基準轉速 (搭配高過彎下限，過彎不降速頓挫)
#define BASE_RPM_MIN             10.0f
#define BASE_RPM_MAX             280.0f
#define TURN_90_RPM              85.0f   // 90 度直角原地旋轉轉速
#define RECOVER_RPM              115.0f  // 衝出線(全白)時的找線旋轉轉速
#define AVOID_RPM                125.0f  // 避障橫移與前進轉速
#define AVOID_REAR_STRAFE_SCALE  0.78f   // 避障橫移後輪平衡係數 (抑制後輪較快偏航)
#define AVOID_STRAFE_RIGHT_FIRST 1       // 1 = 先往右(外側)閃避再左移回線，避免撞進內側方形賽道；0 = 先往左閃避
#define LD2_GPIO_Port            GPIOA
#define LD2_Pin                  GPIO_PIN_5

// --- 3. 90 度轉彎微調參數 (單位: ms) ---
// 外圈賽道皆為平滑圓弧與 S 彎，設為 0 避免壓到寬線時誤觸原地旋轉造成頓挫
#define ENABLE_TURN_90_INTERCEPT 0
#define TURN_90_NUDGE_MS         60      // 偵測到直角後先直走的時間 (對齊轉角)
#define TURN_90_BLIND_MS         200     // 起轉盲區時間 (避免壓在舊線上提早結束)
#define TURN_90_TIMEOUT_MS       1500    // 最長旋轉保護時間 (防卡死)

// --- 4. 超音波避障設定 (32cm 即時觸發 + 急切甩開 + 高速弧形繞回) ---
#define ENABLE_ULTRASONIC_AVOID  1       // 1 = 開啟避障, 0 = 關閉
#define AVOID_DIST_CM            24.0f   // 24cm 觸發，避免太早切出導致提早彎回撞箱
#define SONAR_INTERVAL_MS        50      // 每 50ms 測距一次
#define AVOID_ARC_OUT_FAST_RPM   220.0f  // 第一段急切甩開：內側快輪
#define AVOID_ARC_OUT_SLOW_RPM  -30.0f   // 第一段急切甩開：外側微反轉，瞬間把車頭甩離紙箱
#define AVOID_ARC_OUT_PULSES     380     // 急切甩開脈衝數
#define AVOID_ARC_BACK_FAST_RPM  230.0f  // 第二段高速弧形繞回：外側快輪
#define AVOID_ARC_BACK_SLOW_RPM  45.0f   // 第二段高速弧形繞回：內側 45 RPM，讓弧線從紙箱後方繞回不切箱角
#define AVOID_ARC_BACK_MIN_PULSES 450    // 繞回前 450 pulses 盲區，之後一壓到原黑線立即抓回
#define AVOID_ARC_BACK_MAX_PULSES 1900   // 放寬繞回最大距離上限，避免還沒回到線就提早結束
#define AVOID_ALIGN_PULSES       45      // 第三段壓線後短距回正脈衝數 (提早交回循跡 PID，避免衝過頭)
#define AVOID_COOLDOWN_MS        1500U   // 避障完成後冷卻時間 (ms)，防止剛切回黑線就二次誤觸發
#define AVOID_STRAFE_MS          1200    // 弧形切出安全逾時保護 (ms)
#define AVOID_PASS_MS            2800    // 弧形繞回安全逾時保護 (ms)
#define AVOID_RETURN_TIMEOUT_MS  1800    // 保留相容巨集
#define TEST_RUN_DURATION_MS     30000U  // 按下 B1 後執行 30 秒
#define PID_UPDATE_INTERVAL_MS   20U     // PID 控制週期目標值
#define TELEMETRY_INTERVAL_MS    100U   // 記錄頻率 10 Hz
#define TELEMETRY_DISTANCE_MAX_AGE_MS (2U * SONAR_INTERVAL_MS)
#define TELEMETRY_MAX_SAMPLES    ((TEST_RUN_DURATION_MS / TELEMETRY_INTERVAL_MS) + 2U)
#define FLASH_LOG_BASE_ADDRESS  0x08060000UL  // 保留 STM32F446RE Sector 7
#define FLASH_LOG_SECTOR_BYTES  0x00020000UL  // Sector 7: 128 KB
#define FLASH_LOG_MAGIC         0x5049444CUL
#define FLASH_LOG_LEGACY_VERSION 1U
#define FLASH_LOG_CONFIG_VERSION 2U
#define FLASH_LOG_SAMPLE_VERSION 3U
#define FLASH_LOG_MOTOR_CONFIG_VERSION 4U
#define FLASH_LOG_VERSION       5U
#define LINE_D_FILTER_TAU_S     0.04f   // 外環 D 項指數低通時間常數
// 設為 1 可暫時使用 Nucleo USB VCP 經 USART2/UART5 橋接 HC-05 AT 指令；平常保持 0。
#define ENABLE_HC05_AT_BRIDGE     0
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1; // 4 路 PWM 控制馬達速度
TIM_HandleTypeDef htim2; // 左前輪 (FL) 編碼器
TIM_HandleTypeDef htim3; // 右後輪 (RR) 編碼器
TIM_HandleTypeDef htim4; // 左後輪 (RL) 編碼器
TIM_HandleTypeDef htim5; // 右前輪 (FR) 編碼器

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart5;

/* USER CODE BEGIN PV */
PID_Controller line_pid;
float   last_line_error = 0.0f;
float   last_dist_cm    = 99.0f;
static uint32_t last_dist_tick = 0U;
uint8_t car_running     = 0;     // 上電先停車，放開 B1 後按下才開始 30 秒測試

typedef enum {
    CONTROL_MODE_UNKNOWN = 0U,
    CONTROL_MODE_LINE_PID = 1U,
    CONTROL_MODE_LINE_RECOVERY = 2U,
    CONTROL_MODE_TURN_NUDGE = 3U,
    CONTROL_MODE_TURN_90 = 4U,
    CONTROL_MODE_AVOID_BRAKE = 5U,
    CONTROL_MODE_AVOID_STRAFE = 6U,
    CONTROL_MODE_AVOID_PASS = 7U,
    CONTROL_MODE_AVOID_RETURN = 8U
} ControlMode;

typedef struct {
    uint32_t t_ms;
    float dist_cm;
    uint8_t track_bits;
    uint8_t control_mode;
    uint16_t reserved;
    float line_error;
    float line_pid_output;
    float turn_command_rpm;
    float target_rpm[4];
    float measured_rpm[4];
} RunLogSample;

// v1/v2 Flash sample layout. Keep this definition stable for old logs.
typedef struct {
    uint32_t t_ms;
    float dist_cm;
    uint8_t track_bits;
    float line_error;
    float turn_rpm;
    float target_rpm[4];
    float measured_rpm[4];
} LegacyRunLogSample;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t sample_count;
} LegacyFlashLogHeader;

// v2/v3 metadata layout; retained so existing Flash records remain readable.
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t sample_count;
    uint32_t run_started_tick;
    float base_rpm;
    float line_kp;
    float line_ki;
    float line_kd;
    float line_integral_limit;
    float line_output_limit;
    float wheel_kp[4];
    float wheel_ki[4];
    float wheel_kd[4];
    float wheel_integral_limit;
    float wheel_output_limit;
    float wheel_rpm_filter_tau_s;
    float encoder_ppr;
    uint32_t test_duration_ms;
    uint32_t telemetry_interval_ms;
    uint32_t pid_update_interval_ms;
} LegacyFlashLogHeaderV3;

// v4 metadata layout; retained for reading logs written before line D filtering.
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t sample_count;
    uint32_t run_started_tick;
    float base_rpm;
    float line_kp;
    float line_ki;
    float line_kd;
    float line_integral_limit;
    float line_output_limit;
    float wheel_kp[4];
    float wheel_ki[4];
    float wheel_kd[4];
    float wheel_integral_limit;
    float wheel_output_limit;
    float wheel_rpm_filter_tau_s;
    float encoder_ppr;
    uint32_t test_duration_ms;
    uint32_t telemetry_interval_ms;
    uint32_t pid_update_interval_ms;
    float base_pwm;
    float motor_kp;
} LegacyFlashLogHeaderV4;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t sample_count;
    uint32_t run_started_tick;
    float base_rpm;
    float line_kp;
    float line_ki;
    float line_kd;
    float line_integral_limit;
    float line_output_limit;
    float wheel_kp[4];
    float wheel_ki[4];
    float wheel_kd[4];
    float wheel_integral_limit;
    float wheel_output_limit;
    float wheel_rpm_filter_tau_s;
    float encoder_ppr;
    uint32_t test_duration_ms;
    uint32_t telemetry_interval_ms;
    uint32_t pid_update_interval_ms;
    float base_pwm;
    float motor_kp;
    float line_d_filter_tau_s;
} FlashLogHeader;

_Static_assert((sizeof(FlashLogHeader) % sizeof(uint32_t)) == 0U,
               "Flash log header must be word aligned");
_Static_assert(sizeof(FlashLogHeader) ==
                   (sizeof(LegacyFlashLogHeaderV4) + sizeof(float)),
               "Flash v5 header must append the line D filter constant");
_Static_assert(sizeof(LegacyFlashLogHeaderV4) ==
                   (sizeof(LegacyFlashLogHeaderV3) + (2U * sizeof(float))),
               "Flash v4 header must preserve the v2/v3 metadata prefix");
_Static_assert((sizeof(RunLogSample) % sizeof(uint32_t)) == 0U,
               "Current Flash sample must be word aligned");
_Static_assert((sizeof(LegacyRunLogSample) % sizeof(uint32_t)) == 0U,
               "Legacy Flash sample must be word aligned");

static RunLogSample run_log[TELEMETRY_MAX_SAMPLES];
static FlashLogHeader active_run_config;
static uint16_t run_log_count = 0U;
static uint8_t run_log_ready = 0U;
static uint32_t loaded_flash_version = 0U;
static uint32_t run_started_tick = 0U;
static uint32_t run_last_sample_tick = 0U;
static float configured_base_rpm = BASE_RPM;
static float telemetry_line_pid_output = 0.0f;
static float telemetry_turn_command_rpm = 0.0f;
static uint8_t telemetry_control_mode = CONTROL_MODE_UNKNOWN;
// 自動偵測繞圈方向：積分 (右輪RPM - 左輪RPM) * dt；>= 0 為逆時針(CCW, 外側在右)，< 0 為順時針(CW, 外側在左)
static float loop_dir_accumulator = 0.0f;
static uint8_t Get_Normalized_Track(void);
static uint8_t PID_Settings_May_Change(void);
static void Print_PID_Settings(void);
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
#if ENABLE_HC05_AT_BRIDGE
static void MX_UART5_Init(void);
static void HC05_AT_Bridge(void);
#endif

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// 將 printf 導向 USART2
int _write(int file, char *ptr, int len) {
    HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, HAL_MAX_DELAY);
    return len;
}

static void Init_Competition_GPIO(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = LD2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

    // Nucleo-F446RE 板載 B1 (PC13) 為外部上拉低電位觸發 (按下 = LOW)
    GPIO_InitStruct.Pin = B1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);
}

// 偵測藍色按鈕 (PC13) 按下事件（Active-Low，需穩定 30ms，不阻塞主迴圈）
static uint8_t Check_Blue_Button_Pressed(void) {
    static uint8_t  initialized = 0U;
    static uint8_t  last_raw_state = 0U;
    static uint8_t  stable_pressed = 0U;
    static uint8_t  armed = 0U;
    static uint32_t raw_state_since = 0U;

    // Nucleo-F446RE B1 (PC13) is active-low: pressed = GPIO_PIN_RESET.
    uint8_t pressed = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET) ? 1U : 0U;
    uint32_t now = HAL_GetTick();

    // Capture the boot level without treating it as a press. Require a stable
    // released level before arming, so a floating/high PC13 cannot auto-start.
    if (!initialized) {
        initialized = 1U;
        last_raw_state = pressed;
        stable_pressed = pressed;
        raw_state_since = now;
        return 0U;
    }

    if (pressed != last_raw_state) {
        last_raw_state = pressed;
        raw_state_since = now;
    }

    if (pressed != stable_pressed && (now - raw_state_since) >= 30U) {
        stable_pressed = pressed;
        if (!stable_pressed) {
            armed = 1U;
        } else if (armed) {
            return 1U;
        }
    }

    if (!stable_pressed && !armed && (now - raw_state_since) >= 50U) armed = 1U;
    return 0U;
}

static const FlashLogHeader *Get_Flash_Log_Header(void) {
    return (const FlashLogHeader *)FLASH_LOG_BASE_ADDRESS;
}

static uint8_t Load_Flash_Log(void) {
    const LegacyFlashLogHeader *legacy_header =
        (const LegacyFlashLogHeader *)FLASH_LOG_BASE_ADDRESS;
    if (legacy_header->magic != FLASH_LOG_MAGIC ||
        (legacy_header->version != FLASH_LOG_LEGACY_VERSION &&
         legacy_header->version != FLASH_LOG_CONFIG_VERSION &&
         legacy_header->version != FLASH_LOG_SAMPLE_VERSION &&
         legacy_header->version != FLASH_LOG_MOTOR_CONFIG_VERSION &&
         legacy_header->version != FLASH_LOG_VERSION) ||
        legacy_header->sample_count == 0U ||
        legacy_header->sample_count > TELEMETRY_MAX_SAMPLES) {
        return 0U;
    }

    size_t header_size = (legacy_header->version == FLASH_LOG_LEGACY_VERSION)
        ? sizeof(LegacyFlashLogHeader)
        : (legacy_header->version == FLASH_LOG_VERSION)
            ? sizeof(FlashLogHeader)
            : (legacy_header->version == FLASH_LOG_MOTOR_CONFIG_VERSION)
                ? sizeof(LegacyFlashLogHeaderV4) : sizeof(LegacyFlashLogHeaderV3);
    size_t sample_size = (legacy_header->version >= FLASH_LOG_SAMPLE_VERSION)
        ? sizeof(RunLogSample) : sizeof(LegacyRunLogSample);
    if ((header_size + ((size_t)legacy_header->sample_count * sample_size)) >
        FLASH_LOG_SECTOR_BYTES) {
        return 0U;
    }

    run_log_count = (uint16_t)legacy_header->sample_count;
    loaded_flash_version = legacy_header->version;
    return 1U;
}

static HAL_StatusTypeDef Erase_Flash_Log_Sector(void) {
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_error = 0xFFFFFFFFU;
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = FLASH_SECTOR_7;
    erase.NbSectors = 1U;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    HAL_FLASH_Unlock();
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &sector_error);
    HAL_FLASH_Lock();
    return status;
}

static HAL_StatusTypeDef Save_Run_Log_To_Flash(void) {
    if (run_log_count == 0U ||
        (sizeof(FlashLogHeader) + ((size_t)run_log_count * sizeof(RunLogSample))) > FLASH_LOG_SECTOR_BYTES) {
        return HAL_ERROR;
    }

    FlashLogHeader header = active_run_config;
    header.magic = FLASH_LOG_MAGIC;
    header.version = FLASH_LOG_VERSION;
    header.sample_count = run_log_count;

    HAL_StatusTypeDef status = HAL_OK;
    uint32_t address = FLASH_LOG_BASE_ADDRESS + (uint32_t)sizeof(FlashLogHeader);
    uint32_t word_count = ((uint32_t)run_log_count * (uint32_t)sizeof(RunLogSample)) / sizeof(uint32_t);
    const uint8_t *sample_bytes = (const uint8_t *)run_log;

    HAL_FLASH_Unlock();
    // Keep magic erased until the metadata and all samples have been written.
    const uint8_t *header_bytes = (const uint8_t *)&header;
    for (uint32_t offset = sizeof(uint32_t); offset < sizeof(header); offset += sizeof(uint32_t)) {
        uint32_t word;
        memcpy(&word, header_bytes + offset, sizeof(word));
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                   FLASH_LOG_BASE_ADDRESS + offset, word);
        if (status != HAL_OK) break;
    }

    for (uint32_t i = 0U; i < word_count; i++) {
        if (status != HAL_OK) break;
        uint32_t word;
        memcpy(&word, sample_bytes + (i * sizeof(uint32_t)), sizeof(word));
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address, word);
        if (status != HAL_OK) break;
        address += sizeof(uint32_t);
    }

    // Write magic last so interrupted metadata or sample writes are rejected.
    if (status == HAL_OK) {
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                   FLASH_LOG_BASE_ADDRESS,
                                   FLASH_LOG_MAGIC);
    }
    HAL_FLASH_Lock();
    return status;
}

static void Capture_Run_PID_Config(void) {
    memset(&active_run_config, 0, sizeof(active_run_config));
    active_run_config.magic = FLASH_LOG_MAGIC;
    active_run_config.version = FLASH_LOG_VERSION;
    active_run_config.run_started_tick = run_started_tick;
    active_run_config.base_rpm = configured_base_rpm;
    active_run_config.line_kp = line_pid.Kp;
    active_run_config.line_ki = line_pid.Ki;
    active_run_config.line_kd = line_pid.Kd;
    active_run_config.line_integral_limit = line_pid.integral_limit;
    active_run_config.line_output_limit = line_pid.output_limit;
    active_run_config.wheel_integral_limit = WHEEL_PID_INTEGRAL_LIMIT;
    active_run_config.wheel_output_limit = WHEEL_PID_OUTPUT_LIMIT;
    active_run_config.wheel_rpm_filter_tau_s = WHEEL_RPM_FILTER_TAU_S;
    active_run_config.encoder_ppr = ENCODER_PPR;
    active_run_config.test_duration_ms = TEST_RUN_DURATION_MS;
    active_run_config.telemetry_interval_ms = TELEMETRY_INTERVAL_MS;
    active_run_config.pid_update_interval_ms = PID_UPDATE_INTERVAL_MS;
    active_run_config.base_pwm = (float)MOTOR_BASE_PWM;
    active_run_config.motor_kp = Motor_PID_Get_Base_Kp();
    active_run_config.line_d_filter_tau_s = line_pid.derivative_filter_tau_s;

    for (uint8_t i = 0U; i < 4U; i++) {
        Motor_PID_Get_Gains((uint8_t)(i + 1U),
                            &active_run_config.wheel_kp[i],
                            &active_run_config.wheel_ki[i],
                            &active_run_config.wheel_kd[i],
                            NULL, NULL);
    }
}

static HAL_StatusTypeDef Invalidate_Flash_Log(void) {
    HAL_FLASH_Unlock();
    HAL_StatusTypeDef status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                                  FLASH_LOG_BASE_ADDRESS, 0U);
    HAL_FLASH_Lock();
    return status;
}

// 停車 (競賽模式直接電磁煞車停止不鎖 Flash；實驗模式寫入 Flash 等 MATLAB 下載)
static void Finish_Test_Run(void) {
    if (!car_running && run_log_ready) return;
    car_running = 0U;
    Car_Active_Brake(1000U);
    HAL_Delay(120U);
    Car_Stop();
    Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
    PID_Reset(&line_pid);
    Motor_PID_Reset();
#if COMPETITION_MODE
    run_log_ready = 0U;
#else
    HAL_StatusTypeDef save_status = Save_Run_Log_To_Flash();
    run_log_ready = (save_status == HAL_OK) ? 1U : 0U;
    if (run_log_ready) {
        loaded_flash_version = FLASH_LOG_VERSION;
    }
    if (!run_log_ready) printf("#FLASH_ERROR,SAVE\r\n");
#endif
}

static uint8_t Run_Time_Expired(void) {
    if (!car_running) return 1U;
#if COMPETITION_MODE
    return 0U;
#else
    if ((HAL_GetTick() - run_started_tick) >= TEST_RUN_DURATION_MS) {
        Finish_Test_Run();
        return 1U;
    }
    return 0U;
#endif
}

static size_t Append_Csv_Fixed2(char *buffer, size_t capacity, size_t used, float value) {
    if (used >= capacity) return capacity;

    int32_t scaled = (int32_t)(value * 100.0f);
    uint32_t magnitude = (scaled < 0)
        ? (uint32_t)(-(int64_t)scaled)
        : (uint32_t)scaled;
    int written = snprintf(buffer + used, capacity - used, ",%s%lu.%02lu",
                           (scaled < 0) ? "-" : "",
                           (unsigned long)(magnitude / 100U),
                           (unsigned long)(magnitude % 100U));
    if (written < 0 || (size_t)written >= capacity - used) return capacity;
    return used + (size_t)written;
}

static int Format_PID_Telemetry(char *row, size_t capacity,
                                const RunLogSample *sample) {
    int written = snprintf(row, capacity, "%lu", (unsigned long)sample->t_ms);
    if (written < 0 || (size_t)written >= capacity) return -1;
    size_t used = (size_t)written;

    used = Append_Csv_Fixed2(row, capacity, used, sample->dist_cm);
    if (used >= capacity) return -1;
    written = snprintf(row + used, capacity - used, ",%u,%u",
                       (unsigned int)sample->track_bits,
                       (unsigned int)sample->control_mode);
    if (written < 0 || (size_t)written >= capacity - used) return -1;
    used += (size_t)written;

    const float values[] = {
        sample->line_error, sample->line_pid_output,
        sample->turn_command_rpm,
        sample->target_rpm[0], sample->measured_rpm[0],
        sample->target_rpm[1], sample->measured_rpm[1],
        sample->target_rpm[2], sample->measured_rpm[2],
        sample->target_rpm[3], sample->measured_rpm[3]
    };
    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); i++) {
        used = Append_Csv_Fixed2(row, capacity, used, values[i]);
        if (used >= capacity) return -1;
    }

    if (used + 2U > capacity) return -1;
    row[used++] = '\r';
    row[used++] = '\n';
    return (int)used;
}

static void Capture_Run_Telemetry(void) {
    uint32_t now = HAL_GetTick();
    if (!car_running || run_log_count >= TELEMETRY_MAX_SAMPLES ||
        (now - run_last_sample_tick) < TELEMETRY_INTERVAL_MS) return;

    run_last_sample_tick = now;
    RunLogSample *sample = &run_log[run_log_count++];
    sample->track_bits = Get_Normalized_Track();
    sample->control_mode = telemetry_control_mode;
    sample->reserved = 0U;
    float sample_last_error = last_line_error;
    sample->line_error = Get_Line_Error(sample->track_bits, &sample_last_error);
    sample->t_ms = now - run_started_tick;
    sample->dist_cm = ((now - last_dist_tick) <= TELEMETRY_DISTANCE_MAX_AGE_MS)
        ? last_dist_cm : 999.0f;
    sample->line_pid_output = telemetry_line_pid_output;
    sample->turn_command_rpm = telemetry_turn_command_rpm;
    for (uint8_t i = 0U; i < 4U; i++) {
        sample->target_rpm[i] = Motor_Get_Target_RPM((uint8_t)(i + 1U));
        sample->measured_rpm[i] = Motor_Get_Wheel_RPM((uint8_t)(i + 1U));
    }
}

static void Update_Motors_And_Log(float dt) {
    Motor_Update_Speed_PID(dt);
    Capture_Run_Telemetry();
}

static void Dump_Run_Log(void) {
    static const char header[] =
        "t_ms,dist_cm,track_bits,control_mode,line_error,line_pid_output,turn_command_rpm,"
        "fl_target_rpm,fl_rpm,"
        "rl_target_rpm,rl_rpm,fr_target_rpm,fr_rpm,rr_target_rpm,rr_rpm\r\n";
    char line[32];
    int n;

    if (car_running || !run_log_ready || run_log_count == 0U) {
        const char *message = car_running ? "#DUMP_ERROR,RUNNING\r\n" : "#DUMP_ERROR,NO_DATA\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t *)message, (uint16_t)strlen(message), HAL_MAX_DELAY);
        if (!car_running && run_log_count == 0U) run_log_ready = 0U;
        return;
    }

    if (loaded_flash_version >= FLASH_LOG_CONFIG_VERSION) {
        const FlashLogHeader *config = Get_Flash_Log_Header();
        char config_line[384];
        int config_length = snprintf(config_line, sizeof(config_line),
            "#CONFIG,%lu,%lu,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
            (unsigned long)config->version,
            (unsigned long)config->run_started_tick,
            config->base_rpm,
            config->line_kp, config->line_ki, config->line_kd,
            config->line_integral_limit, config->line_output_limit,
            config->wheel_kp[0], config->wheel_ki[0], config->wheel_kd[0]);
        if (config_length < 0 || (size_t)config_length >= sizeof(config_line)) return;
        size_t config_used = (size_t)config_length;

        for (uint8_t i = 1U; i < 4U; i++) {
            config_length = snprintf(config_line + config_used,
                                     sizeof(config_line) - config_used,
                                     ",%.6f,%.6f,%.6f",
                                     config->wheel_kp[i],
                                     config->wheel_ki[i],
                                     config->wheel_kd[i]);
            if (config_length < 0 ||
                (size_t)config_length >= sizeof(config_line) - config_used) return;
            config_used += (size_t)config_length;
        }

        if (loaded_flash_version >= FLASH_LOG_VERSION) {
            config_length = snprintf(config_line + config_used,
                                     sizeof(config_line) - config_used,
                                     ",%.6f,%.6f,%.6f,%.6f,%lu,%lu,%lu,%.6f,%.6f,%.6f\r\n",
                                     config->wheel_integral_limit,
                                     config->wheel_output_limit,
                                     config->wheel_rpm_filter_tau_s,
                                     config->encoder_ppr,
                                     (unsigned long)config->test_duration_ms,
                                     (unsigned long)config->telemetry_interval_ms,
                                     (unsigned long)config->pid_update_interval_ms,
                                     config->base_pwm, config->motor_kp,
                                     config->line_d_filter_tau_s);
        } else if (loaded_flash_version >= FLASH_LOG_MOTOR_CONFIG_VERSION) {
            const LegacyFlashLogHeaderV4 *config_v4 =
                (const LegacyFlashLogHeaderV4 *)FLASH_LOG_BASE_ADDRESS;
            config_length = snprintf(config_line + config_used,
                                     sizeof(config_line) - config_used,
                                     ",%.6f,%.6f,%.6f,%.6f,%lu,%lu,%lu,%.6f,%.6f\r\n",
                                     config_v4->wheel_integral_limit,
                                     config_v4->wheel_output_limit,
                                     config_v4->wheel_rpm_filter_tau_s,
                                     config_v4->encoder_ppr,
                                     (unsigned long)config_v4->test_duration_ms,
                                     (unsigned long)config_v4->telemetry_interval_ms,
                                     (unsigned long)config_v4->pid_update_interval_ms,
                                     config_v4->base_pwm, config_v4->motor_kp);
        } else {
            config_length = snprintf(config_line + config_used,
                                     sizeof(config_line) - config_used,
                                     ",%.6f,%.6f,%.6f,%.6f,%lu,%lu,%lu\r\n",
                                     config->wheel_integral_limit,
                                     config->wheel_output_limit,
                                     config->wheel_rpm_filter_tau_s,
                                     config->encoder_ppr,
                                     (unsigned long)config->test_duration_ms,
                                     (unsigned long)config->telemetry_interval_ms,
                                     (unsigned long)config->pid_update_interval_ms);
        }
        if (config_length < 0 ||
            (size_t)config_length >= sizeof(config_line) - config_used) return;
        config_used += (size_t)config_length;
        HAL_UART_Transmit(&huart2, (uint8_t *)config_line,
                          (uint16_t)config_used, HAL_MAX_DELAY);
    } else {
        static const char legacy_config[] = "#CONFIG,UNKNOWN,1\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t *)legacy_config,
                          (uint16_t)(sizeof(legacy_config) - 1U), HAL_MAX_DELAY);
    }

    n = snprintf(line, sizeof(line), "#DUMP_BEGIN,%u\r\n", (unsigned int)run_log_count);
    if (n > 0) HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)n, HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart2, (uint8_t *)header, (uint16_t)(sizeof(header) - 1U), HAL_MAX_DELAY);

    size_t header_size = (loaded_flash_version == FLASH_LOG_LEGACY_VERSION)
        ? sizeof(LegacyFlashLogHeader)
        : (loaded_flash_version >= FLASH_LOG_VERSION)
            ? sizeof(FlashLogHeader)
            : (loaded_flash_version == FLASH_LOG_MOTOR_CONFIG_VERSION)
                ? sizeof(LegacyFlashLogHeaderV4) : sizeof(LegacyFlashLogHeaderV3);
    const uint8_t *flash_samples = (const uint8_t *)(FLASH_LOG_BASE_ADDRESS + header_size);
    for (uint16_t i = 0U; i < run_log_count; i++) {
        RunLogSample sample;
        memset(&sample, 0, sizeof(sample));
        if (loaded_flash_version >= FLASH_LOG_SAMPLE_VERSION) {
            memcpy(&sample, flash_samples + ((size_t)i * sizeof(RunLogSample)),
                   sizeof(sample));
        } else {
            LegacyRunLogSample legacy;
            memcpy(&legacy, flash_samples + ((size_t)i * sizeof(LegacyRunLogSample)),
                   sizeof(legacy));
            sample.t_ms = legacy.t_ms;
            sample.dist_cm = legacy.dist_cm;
            sample.track_bits = legacy.track_bits;
            sample.control_mode = CONTROL_MODE_UNKNOWN;
            sample.line_error = legacy.line_error;
            sample.line_pid_output = 0.0f;
            sample.turn_command_rpm = legacy.turn_rpm;
            memcpy(sample.target_rpm, legacy.target_rpm, sizeof(sample.target_rpm));
            memcpy(sample.measured_rpm, legacy.measured_rpm, sizeof(sample.measured_rpm));
        }
        char row[160];
        int row_length = Format_PID_Telemetry(row, sizeof(row), &sample);
        if (row_length > 0) {
            HAL_UART_Transmit(&huart2, (uint8_t *)row, (uint16_t)row_length, HAL_MAX_DELAY);
        }
    }
    static const char end_marker[] = "#DUMP_END\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t *)end_marker, (uint16_t)(sizeof(end_marker) - 1U), HAL_MAX_DELAY);
}

static void Acknowledge_Run_Log(void) {
    const char *message;
    if (car_running) {
        message = "#ACK_ERROR,RUNNING\r\n";
    } else if (!run_log_ready) {
        message = "#ACK_ERROR,NO_DATA\r\n";
    } else if (Invalidate_Flash_Log() != HAL_OK) {
        message = "#ACK_ERROR,FLASH\r\n";
    } else {
        run_log_count = 0U;
        run_log_ready = 0U;
        loaded_flash_version = 0U;
        message = "#ACK_OK\r\n";
    }
    HAL_UART_Transmit(&huart2, (uint8_t *)message, (uint16_t)strlen(message), HAL_MAX_DELAY);
}

static void Poll_UART_Command(void) {
    static char command[96];
    static uint8_t used = 0U;
    uint8_t byte;

    if (HAL_UART_Receive(&huart2, &byte, 1U, 0U) != HAL_OK) return;
    if (byte == '\r') return;
    if (byte == '\n') {
        command[used] = '\0';
        if (strcmp(command, "DUMP") == 0) Dump_Run_Log();
        else if (strcmp(command, "ACK") == 0) Acknowledge_Run_Log();
        else if (strcmp(command, "GET_PID") == 0) Print_PID_Settings();
        else if (strncmp(command, "SET_BASE_RPM,", 13U) == 0) {
            float value;
            char extra;
            if (sscanf(command + 13U, "%f%c", &value, &extra) != 1 ||
                !isfinite(value) || value < BASE_RPM_MIN || value > BASE_RPM_MAX) {
                printf("#PID_SET_ERROR,BASE_RANGE_OR_FORMAT\r\n");
            } else if (PID_Settings_May_Change()) {
                configured_base_rpm = value;
                printf("#PID_SET_OK,BASE_RPM,%.6g\r\n", configured_base_rpm);
            }
        }
        else if (strncmp(command, "SET_LINE_PID,", 13U) == 0) {
            float kp, ki, kd;
            char extra;
            if (sscanf(command + 13U, "%f,%f,%f%c", &kp, &ki, &kd, &extra) != 3 ||
                !isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
                kp < 0.0f || kp > 200.0f || ki < 0.0f || ki > 20.0f ||
                kd < 0.0f || kd > 20.0f) {
                printf("#PID_SET_ERROR,LINE_RANGE_OR_FORMAT\r\n");
            } else if (PID_Settings_May_Change()) {
                float derivative_filter_tau_s = line_pid.derivative_filter_tau_s;
                PID_Init(&line_pid, kp, ki, kd, line_pid.integral_limit,
                         line_pid.output_limit);
                PID_Set_Derivative_Filter_Tau(&line_pid, derivative_filter_tau_s);
                printf("#PID_SET_OK,LINE,%.6g,%.6g,%.6g\r\n", kp, ki, kd);
            }
        }
        else if (strncmp(command, "SET_WHEEL_PID,", 14U) == 0) {
            float kp, ki, kd;
            char extra;
            if (sscanf(command + 14U, "%f,%f,%f%c", &kp, &ki, &kd, &extra) != 3 ||
                !isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
                kp < 0.0f || kp > 40.0f || ki < 0.0f || ki > 65.0f ||
                kd < 0.0f || kd > 2.0f) {
                printf("#PID_SET_ERROR,WHEEL_RANGE_OR_FORMAT\r\n");
            } else if (PID_Settings_May_Change()) {
                Motor_PID_Init(kp, ki, kd);
                printf("#PID_SET_OK,WHEEL_BASE,%.6g,%.6g,%.6g\r\n", kp, ki, kd);
            }
        }
        else if (strncmp(command, "SET_MOTOR_KP,", 13U) == 0) {
            float kp;
            char extra;
            if (sscanf(command + 13U, "%f%c", &kp, &extra) != 1 ||
                !isfinite(kp) || kp < 0.0f || kp > 40.0f) {
                printf("#PID_SET_ERROR,MOTOR_KP_RANGE_OR_FORMAT\r\n");
            } else if (PID_Settings_May_Change()) {
                Motor_PID_Set_Base_Kp(kp);
                printf("#PID_SET_OK,MOTOR_KP,%.6g\r\n", Motor_PID_Get_Base_Kp());
            }
        }
        used = 0U;
        return;
    }
    if (used < (sizeof(command) - 1U)) command[used++] = (char)byte;
    else used = 0U;
}

static uint8_t PID_Settings_May_Change(void) {
    if (car_running) {
        printf("#PID_SET_ERROR,RUNNING\r\n");
        return 0U;
    }
    if (run_log_ready) {
        printf("#PID_SET_ERROR,LOG_PENDING\r\n");
        return 0U;
    }
    return 1U;
}

static void Print_PID_Settings(void) {
    printf("#LIVE_CONFIG,BASE_RPM,%.6g,BASE_PWM,%u,MOTOR_KP,%.6g,LINE_PID,%.6g,%.6g,%.6g,LINE_D_FILTER_TAU,%.6g\r\n",
           configured_base_rpm, (unsigned int)MOTOR_BASE_PWM,
           Motor_PID_Get_Base_Kp(), line_pid.Kp, line_pid.Ki, line_pid.Kd,
           line_pid.derivative_filter_tau_s);
    static const char *wheel_names[4] = {"FL", "RL", "FR", "RR"};
    for (uint8_t i = 0U; i < 4U; i++) {
        float kp, ki, kd;
        Motor_PID_Get_Gains((uint8_t)(i + 1U), &kp, &ki, &kd, NULL, NULL);
        printf("#LIVE_WHEEL,%s,%.6g,%.6g,%.6g\r\n", wheel_names[i], kp, ki, kd);
    }
}

#if ENABLE_HC05_AT_BRIDGE
#define HC05_BRIDGE_QUEUE_SIZE 128U

typedef struct {
    uint8_t data[HC05_BRIDGE_QUEUE_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} HC05_BridgeQueue;

static HC05_BridgeQueue usb_to_bt_queue;
static HC05_BridgeQueue bt_to_usb_queue;
static uint8_t usart2_rx_byte;
static uint8_t uart5_rx_byte;
static uint8_t usart2_tx_byte;
static uint8_t uart5_tx_byte;
static volatile uint8_t usart2_tx_busy;
static volatile uint8_t uart5_tx_busy;

static uint8_t HC05_BridgeQueue_Push(HC05_BridgeQueue *queue, uint8_t byte) {
    uint16_t next = (uint16_t)((queue->head + 1U) % HC05_BRIDGE_QUEUE_SIZE);
    if (next == queue->tail) return 0U;

    queue->data[queue->head] = byte;
    queue->head = next;
    return 1U;
}

static uint8_t HC05_BridgeQueue_Pop(HC05_BridgeQueue *queue, uint8_t *byte) {
    uint16_t tail = queue->tail;
    if (tail == queue->head) return 0U;

    *byte = queue->data[tail];
    queue->tail = (uint16_t)((tail + 1U) % HC05_BRIDGE_QUEUE_SIZE);
    return 1U;
}

static void HC05_Bridge_ServiceTx(UART_HandleTypeDef *uart,
                                  HC05_BridgeQueue *queue,
                                  uint8_t *tx_byte,
                                  volatile uint8_t *tx_busy) {
    if (*tx_busy) return;
    if (!HC05_BridgeQueue_Pop(queue, tx_byte)) return;

    *tx_busy = 1U;
    if (HAL_UART_Transmit_IT(uart, tx_byte, 1U) != HAL_OK) {
        *tx_busy = 0U;
        // Put the byte back at the front if the UART is momentarily busy.
        uint16_t previous = (uint16_t)((queue->tail + HC05_BRIDGE_QUEUE_SIZE - 1U)
                                      % HC05_BRIDGE_QUEUE_SIZE);
        queue->tail = previous;
        queue->data[previous] = *tx_byte;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart) {
    if (uart->Instance == USART2) {
        (void)HC05_BridgeQueue_Push(&usb_to_bt_queue, usart2_rx_byte);
        (void)HAL_UART_Receive_IT(&huart2, &usart2_rx_byte, 1U);
    } else if (uart->Instance == UART5) {
        (void)HC05_BridgeQueue_Push(&bt_to_usb_queue, uart5_rx_byte);
        (void)HAL_UART_Receive_IT(&huart5, &uart5_rx_byte, 1U);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart) {
    if (uart->Instance == USART2) {
        usart2_tx_busy = 0U;
    } else if (uart->Instance == UART5) {
        uart5_tx_busy = 0U;
    }
}

// 暫時把 Nucleo 的 USB VCP (USART2) 與 HC-05 AT UART (UART5) 雙向轉送。
static void HC05_AT_Bridge(void) {
    printf("#HC05_AT_BRIDGE_READY,USB_VCP=38400,PC12_TX_PD2_RX=38400\r\n");

    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_NVIC_SetPriority(UART5_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(UART5_IRQn);

    if (HAL_UART_Receive_IT(&huart2, &usart2_rx_byte, 1U) != HAL_OK ||
        HAL_UART_Receive_IT(&huart5, &uart5_rx_byte, 1U) != HAL_OK) {
        Error_Handler();
    }

    while (1) {
        HC05_Bridge_ServiceTx(&huart5, &usb_to_bt_queue,
                              &uart5_tx_byte, &uart5_tx_busy);
        HC05_Bridge_ServiceTx(&huart2, &bt_to_usb_queue,
                              &usart2_tx_byte, &usart2_tx_busy);
    }
}
#endif

// 統一感測器格式：內部運算一律使用「黑線=1、白底=0」
static uint8_t Get_Normalized_Track(void) {
    uint8_t raw = Read_Track_Sensor() & 0x1F;
#if TRACK_BLACK_IS_ZERO
    return (~raw) & 0x1F;
#else
    return raw;
#endif
}

// 帶內環 PID 持續更新與急停偵測的延遲函式
// 回傳 1 代表正常完成，0 代表中途被藍色按鈕中斷
static uint8_t Run_PID_Delay(uint32_t duration_ms) {
    uint32_t t_start = HAL_GetTick();
    uint32_t last_tick = t_start;
    while ((HAL_GetTick() - t_start) < duration_ms) {
        if (Check_Blue_Button_Pressed()) {
            Finish_Test_Run();
            return 0;
        }
        if (Run_Time_Expired()) return 0;
        uint32_t now = HAL_GetTick();
        if (now - last_tick >= PID_UPDATE_INTERVAL_MS) {
            float actual_dt = (float)(now - last_tick) / 1000.0f;
            if (actual_dt > 0.05f) actual_dt = 0.02f;
            last_tick = now;
            Update_Motors_And_Log(actual_dt);
        }
    }
    return 1;
}

// 90 度直角專用轉彎函式 (dir: -1 = 左轉 90 度, +1 = 右轉 90 度)
static void Turn_90_Degree(int8_t dir) {
    telemetry_control_mode = CONTROL_MODE_TURN_NUDGE;
    telemetry_line_pid_output = 0.0f;
    telemetry_turn_command_rpm = 0.0f;
    // 1. 先微微前進，讓輪子中心更靠近直角轉折點
    if (TURN_90_NUDGE_MS > 0) {
        float nudge_rpm = configured_base_rpm * 0.7f;
        Car_Set_Target_RPM(nudge_rpm, nudge_rpm, nudge_rpm, nudge_rpm);
        if (!Run_PID_Delay(TURN_90_NUDGE_MS)) return;
    }

    // 2. 開始原地旋轉 (FL, RL, FR, RR)
    if (dir < 0) {
        Car_Set_Target_RPM(-TURN_90_RPM, -TURN_90_RPM, TURN_90_RPM, TURN_90_RPM);
    } else {
        Car_Set_Target_RPM(TURN_90_RPM, TURN_90_RPM, -TURN_90_RPM, -TURN_90_RPM);
    }
    telemetry_control_mode = CONTROL_MODE_TURN_90;
    telemetry_turn_command_rpm = (dir < 0) ? -TURN_90_RPM : TURN_90_RPM;

    uint32_t t_start = HAL_GetTick();
    uint32_t last_tick = t_start;

    // 3. 持續更新內環 PID，直到過了盲區且中間感測器重新壓到黑線
    while ((HAL_GetTick() - t_start) < TURN_90_TIMEOUT_MS) {
        if (Check_Blue_Button_Pressed()) {
            Finish_Test_Run();
            return;
        }
        if (Run_Time_Expired()) return;
        uint32_t now = HAL_GetTick();
        if (now - last_tick >= PID_UPDATE_INTERVAL_MS) {
            float actual_dt = (float)(now - last_tick) / 1000.0f;
            if (actual_dt > 0.05f) actual_dt = 0.02f;
            last_tick = now;
            Update_Motors_And_Log(actual_dt);

            if ((now - t_start) > TURN_90_BLIND_MS) {
                uint8_t trk = Get_Normalized_Track();
                if (trk & 0x04) { // 中間感測器 (00100) 抓到黑線
                    break;
                }
            }
        }
    }

    // 4. 重置外環 PID，避免殘留微分項導致回正甩尾
    PID_Reset(&line_pid);
    last_line_error = 0.0f;
}

#if ENABLE_ULTRASONIC_AVOID
// 依編碼器累積脈衝數執行定距閉迴圈移動 (達 min_line_pulses 後壓到黑線即提早結束)
static uint8_t Run_PID_Distance(int32_t target_pulses, uint32_t timeout_ms,
                                uint8_t stop_on_line, int32_t min_line_pulses) {
    Motor_Reset_Odom();
    uint32_t t_start = HAL_GetTick();
    uint32_t last_tick = t_start;
    while (Motor_Get_Avg_Abs_Pulses() < target_pulses &&
           (HAL_GetTick() - t_start) < timeout_ms) {
        if (Check_Blue_Button_Pressed()) {
            Finish_Test_Run();
            return 0U;
        }
        if (Run_Time_Expired()) return 0U;
        uint32_t now = HAL_GetTick();
        if (now - last_tick >= PID_UPDATE_INTERVAL_MS) {
            float actual_dt = (float)(now - last_tick) / 1000.0f;
            if (actual_dt > 0.05f) actual_dt = 0.02f;
            last_tick = now;
            Update_Motors_And_Log(actual_dt);
            if (stop_on_line &&
                Motor_Get_Avg_Abs_Pulses() >= min_line_pulses &&
                Get_Normalized_Track() != 0x00) {
                break;
            }
        }
    }
    return 1U;
}

// 高速零停頓「賽車超車 S 弧形繞障」(依自動偵測的 CW/CCW 方向固定往賽道外側繞過紙箱)
static void Obstacle_Avoidance_Routine(void) {
    telemetry_line_pid_output = 0.0f;
    telemetry_turn_command_rpm = 0.0f;

    // 判斷往哪一側才是賽道外側：
    // CCW (逆時針, loop_dir_accumulator >= 0) -> 外側在右 (outward_right = 1)
    // CW  (順時針, loop_dir_accumulator <  0) -> 外側在左 (outward_right = 0)
    uint8_t outward_right = (loop_dir_accumulator >= -15.0f) ? 1U : 0U;

    // 1. 高速弧形切出 (不停車，直接向右或向左弧線切到紙箱外側)
    telemetry_control_mode = CONTROL_MODE_AVOID_STRAFE;
    if (outward_right) {
        // 往右弧線切出：左輪快、右輪慢
        Car_Set_Target_Diff_RPM(AVOID_ARC_OUT_FAST_RPM, AVOID_ARC_OUT_SLOW_RPM);
    } else {
        // 往左弧線切出：右輪快、左輪慢
        Car_Set_Target_Diff_RPM(AVOID_ARC_OUT_SLOW_RPM, AVOID_ARC_OUT_FAST_RPM);
    }
    if (!Run_PID_Distance(AVOID_ARC_OUT_PULSES, AVOID_STRAFE_MS, 0U, 0)) return;

    // 2. 高速弧形繞過紙箱並切回原賽道 (過盲區後壓到黑線立刻無縫接回循跡)
    telemetry_control_mode = CONTROL_MODE_AVOID_RETURN;
    if (outward_right) {
        // 往左弧線繞回原外圈黑線：左輪慢、右輪快
        Car_Set_Target_Diff_RPM(AVOID_ARC_BACK_SLOW_RPM, AVOID_ARC_BACK_FAST_RPM);
    } else {
        // 往右弧線繞回原外圈黑線：左輪快、右輪慢
        Car_Set_Target_Diff_RPM(AVOID_ARC_BACK_FAST_RPM, AVOID_ARC_BACK_SLOW_RPM);
    }
    if (!Run_PID_Distance(AVOID_ARC_BACK_MAX_PULSES, AVOID_PASS_MS,
                          1U, AVOID_ARC_BACK_MIN_PULSES)) return;

    // 3. 壓回原直線後短距降速回正車頭，並提早交回循跡 PID 避免衝過黑線
    telemetry_control_mode = CONTROL_MODE_AVOID_PASS;
    if (outward_right) {
        Car_Set_Target_Diff_RPM(155.0f, 65.0f);
    } else {
        Car_Set_Target_Diff_RPM(65.0f, 155.0f);
    }
    if (!Run_PID_Distance(AVOID_ALIGN_PULSES, 220U, 0U, 0)) return;

    // 4. 清除外環積分與微分狀態，並預設回正方向誤差（萬一衝過線會立刻往回找線，不會直衝）
    PID_Reset(&line_pid);
    last_line_error = outward_right ? 1.5f : -1.5f;
}
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();
  SystemClock_Config();

#if ENABLE_HC05_AT_BRIDGE
  MX_USART2_UART_Init();
  MX_UART5_Init();
  HC05_AT_Bridge();
  while (1) { }
#endif

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  Init_Competition_GPIO();
  Motor_Encoder_HW_Filter_Init(); // 啟用 TIM2~TIM5 硬體數位輸入濾波
  DWT_Init(); // 啟動微秒計時 (供超音波使用)

  // 1. 啟動 TIM1 四輪 PWM 輸出
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

  // 2. 啟動 TIM2~TIM5 四輪硬體編碼器
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL); // FL
  HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL); // FR
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL); // RL
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); // RR

  // 3. 初始化內環四輪轉速 PID
  Motor_PID_Init(6.0f, 6.5f, 0.02f);
  if (Load_Flash_Log()) {
      run_log_ready = 1U;
  }

  // 4. 初始化外環循跡 PID (高速過彎保持高均速，提高 Kp/Kd 與輸出限幅讓內側輪快速咬彎)
  PID_Init(&line_pid, 58.0f, 0.5f, 3.2f, 20.0f, 210.0f);
  PID_Set_Derivative_Filter_Tau(&line_pid, LINE_D_FILTER_TAU_S);

  uint32_t last_pid_tick = HAL_GetTick();
#if ENABLE_ULTRASONIC_AVOID
  uint32_t last_sonar_tick = HAL_GetTick();
  uint32_t avoid_cooldown_until = 0U;
  uint8_t  obstacle_hits   = 0;
#endif

  printf("#EVENT,SYSTEM_READY\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      // 0. MATLAB 停車後送 DUMP；B1 開始 30 秒測試，運行中再按可提早急停。
      Poll_UART_Command();
      if (car_running && Run_Time_Expired()) continue;

      if (Check_Blue_Button_Pressed()) {
          if (car_running) {
              Finish_Test_Run();
          } else if (COMPETITION_MODE || !run_log_ready) {
#if COMPETITION_MODE
              // 競賽模式：不擦除 Flash、不受 ACK 鎖定，給 0.5 秒放手緩衝後起跑
              HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
              HAL_Delay(500U);
#else
              if (Erase_Flash_Log_Sector() != HAL_OK) {
                  printf("#FLASH_ERROR,ERASE\r\n");
                  continue;
              }
#endif
              run_log_count = 0U;
              car_running = 1U;
              run_started_tick = HAL_GetTick();
              last_dist_cm = 999.0f;
              last_dist_tick = run_started_tick;
              Capture_Run_PID_Config();
              run_last_sample_tick = run_started_tick;
              last_pid_tick = run_started_tick;
              telemetry_control_mode = CONTROL_MODE_UNKNOWN;
              telemetry_line_pid_output = 0.0f;
              telemetry_turn_command_rpm = 0.0f;
              loop_dir_accumulator = 0.0f;
              PID_Reset(&line_pid);
              Motor_PID_Reset();
#if ENABLE_ULTRASONIC_AVOID
              last_sonar_tick = run_started_tick;
              avoid_cooldown_until = 0U;
              obstacle_hits   = 0;
#endif
          }
      }

      // 停止狀態下鎖住四輪不動作，綠燈 LD2 慢閃心跳
      if (!car_running) {
          Car_Stop();
          HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin,
                            ((HAL_GetTick() % 2000U) < 100U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
          continue;
      }
      HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin,
                        ((HAL_GetTick() % 400U) < 200U) ? GPIO_PIN_SET : GPIO_PIN_RESET);

      uint32_t now = HAL_GetTick();

#if ENABLE_ULTRASONIC_AVOID
      // 1. 每 80ms 執行一次超音波避障檢查 (連續 2 次達門檻才觸發)
      if (now - last_sonar_tick >= SONAR_INTERVAL_MS) {
          last_sonar_tick = now;
          float d = Read_Ultrasonic_Distance();

          // 過濾異常 0 值或超過 400cm 的無效讀數
          if (d >= 2.0f && d <= 400.0f) {
              last_dist_cm = d;
              last_dist_tick = HAL_GetTick();
              if (d < AVOID_DIST_CM) {
                  obstacle_hits++;
              } else {
                  obstacle_hits = 0;
              }
          } else {
              last_dist_cm = 999.0f;
              last_dist_tick = HAL_GetTick();
              obstacle_hits = 0;
          }

          if (obstacle_hits >= 1 &&
              (avoid_cooldown_until == 0U || (int32_t)(now - avoid_cooldown_until) >= 0)) {
              obstacle_hits = 0;
              Obstacle_Avoidance_Routine();
              last_pid_tick   = HAL_GetTick();
              last_sonar_tick = last_pid_tick;
              avoid_cooldown_until = last_pid_tick + AVOID_COOLDOWN_MS;
              continue;
          }
      }
#endif

      // 2. 每 20ms 執行一次循跡決策與串級 PID 更新
      if (now - last_pid_tick >= PID_UPDATE_INTERVAL_MS) {
          float actual_dt = (float)(now - last_pid_tick) / 1000.0f;
          // 保護 dt 上限，避免超音波測距耗時造成 PID 積分/微分突波
          if (actual_dt > 0.05f) actual_dt = 0.02f;
          last_pid_tick = now;

          // 讀取並標準化 5 路循跡 (黑=1, 白=0)
          uint8_t trk = Get_Normalized_Track();

          // 0. 交叉口 / 十字路口 (全黑 11111)：平順直行通過，不誤觸 90 度轉彎
          if (trk == 0x1F) {
              float cross_rpm = configured_base_rpm * 0.85f;
              telemetry_control_mode = CONTROL_MODE_LINE_PID;
              telemetry_line_pid_output = 0.0f;
              telemetry_turn_command_rpm = 0.0f;
              Car_Set_Target_RPM(cross_rpm, cross_rpm, cross_rpm, cross_rpm);
              Update_Motors_And_Log(actual_dt);
              continue;
          }
#if ENABLE_TURN_90_INTERCEPT
          // A. 攔截左 90 度直角：11100 (0x1C) 或 11110 (0x1E)
          else if (trk == 0x1C || trk == 0x1E) {
              telemetry_control_mode = CONTROL_MODE_TURN_NUDGE;
              telemetry_line_pid_output = 0.0f;
              Turn_90_Degree(-1);
              last_pid_tick = HAL_GetTick();
              continue;
          }
          // B. 攔截右 90 度直角：00111 (0x07) 或 01111 (0x0F)
          else if (trk == 0x07 || trk == 0x0F) {
              telemetry_control_mode = CONTROL_MODE_TURN_NUDGE;
              telemetry_line_pid_output = 0.0f;
              Turn_90_Degree(1);
              last_pid_tick = HAL_GetTick();
              continue;
          }
#endif
          // C. 衝出黑線 (全白 00000)：依衝出前最後誤差方向原地找回黑線
          else if (trk == 0x00) {
              telemetry_control_mode = CONTROL_MODE_LINE_RECOVERY;
              telemetry_line_pid_output = 0.0f;
              if (last_line_error < 0.0f) {
                  telemetry_turn_command_rpm = -RECOVER_RPM;
                  Car_Set_Target_RPM(-RECOVER_RPM, -RECOVER_RPM, RECOVER_RPM, RECOVER_RPM);
              } else if (last_line_error > 0.0f) {
                  telemetry_turn_command_rpm = RECOVER_RPM;
                  Car_Set_Target_RPM(RECOVER_RPM, RECOVER_RPM, -RECOVER_RPM, -RECOVER_RPM);
              } else {
                  telemetry_turn_command_rpm = 0.0f;
                  float slow = configured_base_rpm * 0.6f;
                  Car_Set_Target_RPM(slow, slow, slow, slow);
              }
              Update_Motors_And_Log(actual_dt);
              continue;
          }

          // D. 一般直線與緩彎：串級 PID 控制 + 彎道自適應降速 (提升過彎平滑度)
          float error = Get_Line_Error(trk, &last_line_error);
          float turn_rpm = PID_Compute(&line_pid, error, actual_dt);
          telemetry_control_mode = CONTROL_MODE_LINE_PID;
          telemetry_line_pid_output = turn_rpm;
          telemetry_turn_command_rpm = turn_rpm;

          float curve_scale = 1.0f - 0.10f * fabsf(error);
          if (curve_scale < 0.78f) curve_scale = 0.78f;
          float effective_base = configured_base_rpm * curve_scale;

          float left_target  = effective_base + turn_rpm;
          float right_target = effective_base - turn_rpm;

          Car_Set_Target_RPM(left_target, left_target, right_target, right_target);
          Update_Motors_And_Log(actual_dt);

          // 累積編碼器左右輪速差以自動判別目前為逆時針(>=0)或順時針(<0)繞行外圈
          float yaw_proxy = (Motor_Get_Wheel_RPM(3U) + Motor_Get_Wheel_RPM(4U)) -
                            (Motor_Get_Wheel_RPM(1U) + Motor_Get_Wheel_RPM(2U));
          loop_dir_accumulator += yaw_proxy * actual_dt;
          if (loop_dir_accumulator > 500.0f) loop_dir_accumulator = 500.0f;
          else if (loop_dir_accumulator < -500.0f) loop_dir_accumulator = -500.0f;
      }
  }
  /* USER CODE END WHILE */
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
#if ENABLE_HC05_AT_BRIDGE
  huart2.Init.BaudRate = 38400;
#else
  huart2.Init.BaudRate = 115200;
#endif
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

#if ENABLE_HC05_AT_BRIDGE
static void MX_UART5_Init(void)
{
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 38400;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
}
#endif

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);

  /* 馬達方向 (PC0~PC3, PC8, PC9) 與超音波 Trig (PC10) */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                       |GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* 超音波 Echo (PC11) */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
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

  /* 5 路循跡感測器輸入 (PB1, PB2, PB13, PB14, PB15) */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
