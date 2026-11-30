/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (Cascaded PID + Avoidance + Telemetry)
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

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CONTROL_DT         0.02f   // PID 控制週期 20ms (50Hz)
#define BASE_RPM           90.0f   // 直行基準目標轉速 (RPM)
#define AVOID_RPM          80.0f   // 避障橫移與繞行轉速 (RPM)
#define AVOID_DIST_CM      18.0f   // 觸發避障距離 (cm)

// 避障繞行圈數設定 (1.0 圈 = 585 脈衝，請依實際障礙物大小微調)
#define AVOID_STRAFE_REV   1.2f    // 左移閃開障礙物的輪子圈數
#define AVOID_PASS_REV     1.8f    // 前進通過障礙物的輪子圈數
#define AVOID_RETURN_MAX   2.2f    // 右移找回黑線的最大圈數上限
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1; // 四輪 PWM
TIM_HandleTypeDef htim2; // 左前輪 (FL) 編碼器
TIM_HandleTypeDef htim3; // 右後輪 (RR) 編碼器
TIM_HandleTypeDef htim4; // 左後輪 (RL) 編碼器
TIM_HandleTypeDef htim5; // 右前輪 (FR) 編碼器

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
PID_Controller line_pid;
float last_line_error = 0.0f;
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

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// 將 printf 重新導向至 USART2 (ST-Link Virtual COM Port)
int _write(int file, char *ptr, int len) {
    HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, 100);
    return len;
}

// 依目標轉速與「指定輪子圈數」執行閉迴圈移動 (stop_on_line=1 時壓到黑線即提前結束)
static void Car_Move_By_Rotations(float fl, float rl, float fr, float rr, float rotations, uint8_t stop_on_line) {
    int32_t target_pulses = (int32_t)(rotations * ENCODER_PPR);
    Motor_Reset_Odom();
    Motor_PID_Reset();
    Car_Set_Target_RPM(fl, rl, fr, rr);

    uint32_t last_tick = HAL_GetTick();
    while (Motor_Get_Avg_Abs_Pulses() < target_pulses) {
        if (stop_on_line && Read_Track_Sensor() != 0x00) {
            break; // 重新抓到黑線，立刻跳出
        }

        uint32_t now = HAL_GetTick();
        if (now - last_tick >= 20) {
            last_tick = now;
            Motor_Update_Speed_PID(CONTROL_DT);
        }
    }
    Car_Stop();
    HAL_Delay(150);
}

// 麥克納姆輪編碼器精準避障程序
static void Obstacle_Avoidance_Routine(void) {
    Car_Stop();
    HAL_Delay(200);

    // 1. 向左橫移離開障礙物 (FL:-, RL:+, FR:+, RR:-)
    Car_Move_By_Rotations(-AVOID_RPM, AVOID_RPM, AVOID_RPM, -AVOID_RPM, AVOID_STRAFE_REV, 0);

    // 2. 前進繞過障礙物 (四輪正轉)
    Car_Move_By_Rotations(AVOID_RPM, AVOID_RPM, AVOID_RPM, AVOID_RPM, AVOID_PASS_REV, 0);

    // 3. 向右橫移找回黑線 (FL:+, RL:-, FR:-, RR:+)，偵測到黑線立刻停止
    Car_Move_By_Rotations(AVOID_RPM, -AVOID_RPM, -AVOID_RPM, AVOID_RPM, AVOID_RETURN_MAX, 1);

    // 重置所有 PID 積分，避免歸線時暴衝
    PID_Reset(&line_pid);
    Motor_PID_Reset();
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
  HAL_Init();

  /* Configure the system clock */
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
  DWT_Init(); // 啟動微秒計時器 (供 HC-SR04 使用，不佔用 Timer)

  // 啟動 TIM1 四輪 PWM
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

  // 啟動四輪硬體編碼器
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL); // FL
  HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL); // FR
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL); // RL
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); // RR

  // 初始化內環四輪轉速 PID (輸入誤差: RPM，輸出: 0~1000 PWM)
  Motor_PID_Init(6.0f, 18.0f, 0.1f);

  // 初始化外環循跡 PID (輸入誤差: -2.5~+2.5，輸出: 左右輪差速 RPM)
  PID_Init(&line_pid, 35.0f, 0.0f, 2.5f, 30.0f, 90.0f);

  uint32_t last_pid_tick   = HAL_GetTick();
  uint32_t last_sonar_tick = HAL_GetTick();
  uint32_t last_print_tick = HAL_GetTick();

  uint8_t  obstacle_hits   = 0;
  uint8_t  track_val       = 0;
  float    current_dist    = 999.0f;
  float    line_err        = 0.0f;
  float    left_target     = 0.0f;
  float    right_target    = 0.0f;

  printf("Cascaded PID & Avoidance System Ready!\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      uint32_t now = HAL_GetTick();

      // 1. 每 60ms 執行一次超音波避障偵測 (連續 2 次小於門檻才觸發)
      if (now - last_sonar_tick >= 60) {
          last_sonar_tick = now;
          current_dist = Read_Ultrasonic_Distance();

          if (current_dist > 2.0f && current_dist < AVOID_DIST_CM) {
              obstacle_hits++;
          } else {
              obstacle_hits = 0;
          }

          if (obstacle_hits >= 2) {
              obstacle_hits = 0;
              printf(">>> OBSTACLE DETECTED (Dist: %d.%dcm)! Avoiding...\r\n",
                     (int)current_dist, ((int)(current_dist * 10.0f)) % 10);
              Obstacle_Avoidance_Routine();
              last_pid_tick   = HAL_GetTick();
              last_print_tick = HAL_GetTick();
              continue;
          }
      }

      // 2. 每 20ms 執行一次「外環循跡 PID -> 內環轉速 PID」
      if (now - last_pid_tick >= 20) {
          last_pid_tick = now;

          track_val      = Read_Track_Sensor();
          line_err       = Get_Line_Error(track_val, &last_line_error);
          float turn_rpm = PID_Compute(&line_pid, line_err, CONTROL_DT);

          // 若轉向修正方向相反，將下兩行的 + / - 對調即可
          left_target  = BASE_RPM + turn_rpm;
          right_target = BASE_RPM - turn_rpm;
          Car_Set_Target_Diff_RPM(left_target, right_target);

          Motor_Update_Speed_PID(CONTROL_DT);
      }

      // 3. 每 200ms 透過 USART2 印出即時狀態到 Tera Term (免開 %f 浮點數支援)
      if (now - last_print_tick >= 200) {
          last_print_tick = now;

          int  dist_10  = (int)(current_dist * 10.0f);
          int  err_10   = (int)(line_err * 10.0f);
          char err_sign = (err_10 < 0) ? '-' : '+';
          int  err_abs  = (err_10 < 0) ? -err_10 : err_10;

          printf("Dist:%3d.%dcm | Trk:%d%d%d%d%d (Err:%c%d.%d) | Tgt L/R:%3d/%3d | RPM FL:%3d RL:%3d FR:%3d RR:%3d\r\n",
                 dist_10 / 10, dist_10 % 10,
                 (track_val >> 4) & 1, (track_val >> 3) & 1, (track_val >> 2) & 1,
                 (track_val >> 1) & 1, (track_val >> 0) & 1,
                 err_sign, err_abs / 10, err_abs % 10,
                 (int)left_target, (int)right_target,
                 (int)Motor_Get_Wheel_RPM(1), (int)Motor_Get_Wheel_RPM(2),
                 (int)Motor_Get_Wheel_RPM(3), (int)Motor_Get_Wheel_RPM(4));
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
  * @brief TIM1 Initialization Function (馬達 4 路 PWM)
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
  * @brief TIM2 Initialization Function (左前輪編碼器)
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
  * @brief TIM3 Initialization Function (右後輪編碼器)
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
  * @brief TIM4 Initialization Function (左後輪編碼器)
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
  * @brief TIM5 Initialization Function (右前輪編碼器)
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
  HAL_GPIO_WritePin(GPIOC, IN1_PIN_Pin|IN2_PIN_Pin|IN3_PIN_Pin|IN4_PIN_Pin
                          |IN5_PIN_Pin|IN6_PIN_Pin|Trig_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, IN7_PIN_Pin|IN8_PIN_Pin, GPIO_PIN_RESET);

  /* 馬達方向 (PC0~PC3, PC8, PC9) 與超音波 Trig (PC10) */
  GPIO_InitStruct.Pin = IN1_PIN_Pin|IN2_PIN_Pin|IN3_PIN_Pin|IN4_PIN_Pin
                       |IN5_PIN_Pin|IN6_PIN_Pin|Trig_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* 超音波 Echo (PC11) */
  GPIO_InitStruct.Pin = Echo_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(Echo_GPIO_Port, &GPIO_InitStruct);

  /* 馬達方向 (PB8, PB9) */
  GPIO_InitStruct.Pin = IN7_PIN_Pin|IN8_PIN_Pin;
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
