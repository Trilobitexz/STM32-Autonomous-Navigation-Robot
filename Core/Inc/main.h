/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define L298N_IN1_Pin GPIO_PIN_0
#define L298N_IN1_GPIO_Port GPIOC
#define L298N_IN2_Pin GPIO_PIN_1
#define L298N_IN2_GPIO_Port GPIOC
#define L298N_IN3_Pin GPIO_PIN_2
#define L298N_IN3_GPIO_Port GPIOC
#define L298N_IN4_Pin GPIO_PIN_3
#define L298N_IN4_GPIO_Port GPIOC
#define L298N_IN5_Pin GPIO_PIN_9
#define L298N_IN5_GPIO_Port GPIOC
#define L298N_IN6_Pin GPIO_PIN_8
#define L298N_IN6_GPIO_Port GPIOC
#define L298N_IN7_Pin GPIO_PIN_9
#define L298N_IN7_GPIO_Port GPIOB
#define L298N_IN8_Pin GPIO_PIN_8
#define L298N_IN8_GPIO_Port GPIOB
#define BT_AT_TX_Pin GPIO_PIN_12
#define BT_AT_TX_GPIO_Port GPIOC
#define BT_AT_RX_Pin GPIO_PIN_2
#define BT_AT_RX_GPIO_Port GPIOD
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define Trig_Pin GPIO_PIN_10
#define Trig_GPIO_Port GPIOC
#define Echo_Pin GPIO_PIN_11
#define Echo_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
