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
#include <stdio.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// --- 1. 感測器極性設定 ---
// 1: Read_Track_Sensor() 回傳「黑線=0、白底=1」
// 0: 若 sensor.c 內部已反相成「黑線=1、白底=0」，請改為 0
#define TRACK_BLACK_IS_ZERO      1

// --- 2. 速度與控制週期設定 (保留目前完美的循跡參數) ---
#define BASE_RPM                 85.0f   // 直行基準轉速
#define TURN_90_RPM              65.0f   // 90 度直角原地旋轉轉速
#define RECOVER_RPM              60.0f   // 衝出線(全白)時的找線旋轉轉速
#define AVOID_RPM                75.0f   // 避障橫移與前進轉速

// --- 3. 90 度轉彎微調參數 (單位: ms) ---
#define TURN_90_NUDGE_MS         60      // 偵測到直角後先直走的時間 (對齊轉角)
#define TURN_90_BLIND_MS         220     // 起轉盲區時間 (避免壓在舊線上提早結束)
#define TURN_90_TIMEOUT_MS       1200    // 最長旋轉保護時間 (防卡死)

// --- 4. 超音波避障設定 ---
#define ENABLE_ULTRASONIC_AVOID  1       // 1 = 開啟避障, 0 = 關閉
#define AVOID_DIST_CM            18.0f   // 觸發避障距離 (cm)
#define SONAR_INTERVAL_MS        80      // 每 80ms 測距一次 (避免回波重疊干擾)
#define AVOID_STRAFE_MS          700     // 向左橫移閃避時間 (依障礙物寬度調整)
#define AVOID_PASS_MS            900     // 前進繞過時間 (依障礙物長度調整)
#define AVOID_RETURN_TIMEOUT_MS  1500    // 向右橫移找回黑線最長時間
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1; // 4 路 PWM 控制馬達速度
TIM_HandleTypeDef htim2; // 左前輪 (FL) 編碼器
TIM_HandleTypeDef htim3; // 右後輪 (RR) 編碼器
TIM_HandleTypeDef htim4; // 左後輪 (RL) 編碼器
TIM_HandleTypeDef htim5; // 右前輪 (FR) 編碼器

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
PID_Controller line_pid;
float   last_line_error = 0.0f;
float   last_dist_cm    = 99.0f;
uint8_t car_running     = 1;     // 1 = 運行中, 0 = 停止 (若想上電先停著按了才跑，改為 0)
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

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// 將 printf 導向 USART2
int _write(int file, char *ptr, int len) {
    HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, HAL_MAX_DELAY);
    return len;
}

// 偵測藍色按鈕 (PC13) 按下事件（內建 200ms 防彈跳，不阻塞主迴圈）
static uint8_t Check_Blue_Button_Pressed(void) {
    static uint8_t  last_state = 1;
    static uint32_t last_press_tick = 0;

    uint8_t  cur_state = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET) ? 0 : 1;
    uint32_t now = HAL_GetTick();

    if (last_state == 1 && cur_state == 0 && (now - last_press_tick > 200)) {
        last_press_tick = now;
        last_state = cur_state;
        return 1;
    }
    last_state = cur_state;
    return 0;
}

// 立即急停並重置內外環 PID
static void Emergency_Stop(void) {
    car_running = 0;
    Car_Stop();
    Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
    PID_Reset(&line_pid);
    Motor_PID_Reset();
    printf(">>> CAR STOPPED (Press Blue Button to Resume)\r\n");
}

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
            Emergency_Stop();
            return 0;
        }
        uint32_t now = HAL_GetTick();
        if (now - last_tick >= 20) {
            float actual_dt = (float)(now - last_tick) / 1000.0f;
            if (actual_dt > 0.05f) actual_dt = 0.02f;
            last_tick = now;
            Motor_Update_Speed_PID(actual_dt);
        }
    }
    return 1;
}

// 90 度直角專用轉彎函式 (dir: -1 = 左轉 90 度, +1 = 右轉 90 度)
static void Turn_90_Degree(int8_t dir) {
    // 1. 先微微前進，讓輪子中心更靠近直角轉折點
    if (TURN_90_NUDGE_MS > 0) {
        float nudge_rpm = BASE_RPM * 0.7f;
        Car_Set_Target_RPM(nudge_rpm, nudge_rpm, nudge_rpm, nudge_rpm);
        if (!Run_PID_Delay(TURN_90_NUDGE_MS)) return;
    }

    // 2. 開始原地旋轉 (FL, RL, FR, RR)
    if (dir < 0) {
        Car_Set_Target_RPM(-TURN_90_RPM, -TURN_90_RPM, TURN_90_RPM, TURN_90_RPM);
    } else {
        Car_Set_Target_RPM(TURN_90_RPM, TURN_90_RPM, -TURN_90_RPM, -TURN_90_RPM);
    }

    uint32_t t_start = HAL_GetTick();
    uint32_t last_tick = t_start;

    // 3. 持續更新內環 PID，直到過了盲區且中間感測器重新壓到黑線
    while ((HAL_GetTick() - t_start) < TURN_90_TIMEOUT_MS) {
        if (Check_Blue_Button_Pressed()) {
            Emergency_Stop();
            return;
        }
        uint32_t now = HAL_GetTick();
        if (now - last_tick >= 20) {
            float actual_dt = (float)(now - last_tick) / 1000.0f;
            if (actual_dt > 0.05f) actual_dt = 0.02f;
            last_tick = now;
            Motor_Update_Speed_PID(actual_dt);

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
// 麥克納姆輪橫移避障流程 (支援藍色按鈕隨時中斷)
static void Obstacle_Avoidance_Routine(void) {
    Car_Stop();
    Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
    Motor_PID_Reset();
    if (!Run_PID_Delay(200)) return;

    // 1. 向左橫移閃避 (FL:-, RL:+, FR:+, RR:-)
    Car_Set_Target_RPM(-AVOID_RPM, AVOID_RPM, AVOID_RPM, -AVOID_RPM);
    if (!Run_PID_Delay(AVOID_STRAFE_MS)) return;

    // 2. 前進繞過障礙物
    Car_Set_Target_RPM(AVOID_RPM, AVOID_RPM, AVOID_RPM, AVOID_RPM);
    if (!Run_PID_Delay(AVOID_PASS_MS)) return;

    // 3. 向右橫移直到重新壓到黑線 (FL:+, RL:-, FR:-, RR:+)
    Car_Set_Target_RPM(AVOID_RPM, -AVOID_RPM, -AVOID_RPM, AVOID_RPM);
    uint32_t t_start = HAL_GetTick();
    uint32_t last_tick = t_start;
    while ((HAL_GetTick() - t_start) < AVOID_RETURN_TIMEOUT_MS) {
        if (Check_Blue_Button_Pressed()) {
            Emergency_Stop();
            return;
        }
        uint32_t now = HAL_GetTick();
        if (now - last_tick >= 20) {
            float actual_dt = (float)(now - last_tick) / 1000.0f;
            if (actual_dt > 0.05f) actual_dt = 0.02f;
            last_tick = now;
            Motor_Update_Speed_PID(actual_dt);
            if (Get_Normalized_Track() != 0x00) {
                break;
            }
        }
    }

    Car_Stop();
    Car_Set_Target_RPM(0.0f, 0.0f, 0.0f, 0.0f);
    Motor_PID_Reset();
    if (!Run_PID_Delay(100)) return;

    PID_Reset(&line_pid);
    last_line_error = 0.0f;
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

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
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
  Motor_PID_Init(4.0f, 6.5f, 0.0f);

  // 4. 初始化外環循跡 PID (輸出上限 > BASE_RPM，允許急彎內側輪反轉)
  PID_Init(&line_pid, 48.0f, 0.0f, 5.5f, 20.0f, 120.0f);

  uint32_t last_pid_tick = HAL_GetTick();
  uint32_t last_log_tick = HAL_GetTick();
#if ENABLE_ULTRASONIC_AVOID
  uint32_t last_sonar_tick = HAL_GetTick();
  uint8_t  obstacle_hits   = 0;
#endif

  printf("System Ready! BASE_RPM=%.0f, SONAR=%d\r\n", BASE_RPM, ENABLE_ULTRASONIC_AVOID);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      // 0. 檢查藍色按鈕 (PC13)：切換急停 / 恢復
      if (Check_Blue_Button_Pressed()) {
          if (car_running) {
              Emergency_Stop();
          } else {
              car_running   = 1;
              last_pid_tick = HAL_GetTick();
              last_log_tick = last_pid_tick;
#if ENABLE_ULTRASONIC_AVOID
              last_sonar_tick = last_pid_tick;
              obstacle_hits   = 0;
#endif
              printf(">>> CAR RESUMED!\r\n");
          }
      }

      // 停止狀態下鎖住四輪不動作
      if (!car_running) {
          Car_Stop();
          continue;
      }

      uint32_t now = HAL_GetTick();

#if ENABLE_ULTRASONIC_AVOID
      // 1. 每 80ms 執行一次超音波避障檢查 (連續 2 次達門檻才觸發)
      if (now - last_sonar_tick >= SONAR_INTERVAL_MS) {
          last_sonar_tick = now;
          float d = Read_Ultrasonic_Distance();

          // 過濾異常 0 值或超過 400cm 的無效讀數
          if (d >= 2.0f && d <= 400.0f) {
              last_dist_cm = d;
              if (d < AVOID_DIST_CM) {
                  obstacle_hits++;
              } else {
                  obstacle_hits = 0;
              }
          } else {
              obstacle_hits = 0;
          }

          if (obstacle_hits >= 2) {
              obstacle_hits = 0;
              printf("OBSTACLE (%.1fcm)! Avoiding...\r\n", last_dist_cm);
              Obstacle_Avoidance_Routine();
              last_pid_tick   = HAL_GetTick();
              last_sonar_tick = last_pid_tick;
              continue;
          }
      }
#endif

      // 2. 每 20ms 執行一次循跡決策與串級 PID 更新
      if (now - last_pid_tick >= 20) {
          float actual_dt = (float)(now - last_pid_tick) / 1000.0f;
          // 保護 dt 上限，避免超音波測距耗時造成 PID 積分/微分突波
          if (actual_dt > 0.05f) actual_dt = 0.02f;
          last_pid_tick = now;

          // 讀取並標準化 5 路循跡 (黑=1, 白=0)
          uint8_t trk = Get_Normalized_Track();

          // A. 攔截左 90 度直角：11100 (0x1C) 或 11110 (0x1E)
          if (trk == 0x1C || trk == 0x1E) {
              printf("90-DEG LEFT DETECTED!\r\n");
              Turn_90_Degree(-1);
              last_pid_tick = HAL_GetTick();
              continue;
          }
          // B. 攔截右 90 度直角：00111 (0x07) 或 01111 (0x0F)
          else if (trk == 0x07 || trk == 0x0F) {
              printf("90-DEG RIGHT DETECTED!\r\n");
              Turn_90_Degree(1);
              last_pid_tick = HAL_GetTick();
              continue;
          }
          // C. 衝出黑線 (全白 00000)：依衝出前最後誤差方向原地找回黑線
          else if (trk == 0x00) {
              if (last_line_error < 0.0f) {
                  Car_Set_Target_RPM(-RECOVER_RPM, -RECOVER_RPM, RECOVER_RPM, RECOVER_RPM);
              } else if (last_line_error > 0.0f) {
                  Car_Set_Target_RPM(RECOVER_RPM, RECOVER_RPM, -RECOVER_RPM, -RECOVER_RPM);
              } else {
                  float slow = BASE_RPM * 0.6f;
                  Car_Set_Target_RPM(slow, slow, slow, slow);
              }
              Motor_Update_Speed_PID(actual_dt);
              continue;
          }

          // D. 一般直線與緩彎：串級 PID 控制
          float error = Get_Line_Error(trk, &last_line_error);
          float turn_rpm = PID_Compute(&line_pid, error, actual_dt);

          float left_target  = BASE_RPM + turn_rpm;
          float right_target = BASE_RPM - turn_rpm;

          Car_Set_Target_RPM(left_target, left_target, right_target, right_target);
          Motor_Update_Speed_PID(actual_dt);

          // 3. 每 100ms 印出一次狀態 Log (包含超音波距離)
          if (now - last_log_tick >= 100) {
              last_log_tick = now;
              printf("Dist:%5.1fcm | Trk:%d%d%d%d%d (Err:%+4.1f) | Tgt L/R:%3.0f/%3.0f\r\n",
                     last_dist_cm,
                     (trk >> 4) & 1, (trk >> 3) & 1, (trk >> 2) & 1, (trk >> 1) & 1, trk & 1,
                     error, left_target, right_target);
          }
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

  /* 超音波 Echo (PC11) 與 藍色按鈕 B1 (PC13) */
  GPIO_InitStruct.Pin = GPIO_PIN_11 | GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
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
