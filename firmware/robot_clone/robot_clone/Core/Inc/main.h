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
#include "stm32g4xx_hal.h"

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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define GAUGE_INT_Pin GPIO_PIN_13
#define GAUGE_INT_GPIO_Port GPIOC
#define GAUGE_INT_EXTI_IRQn EXTI15_10_IRQn
#define MOTOR_B_IN2_Pin GPIO_PIN_0
#define MOTOR_B_IN2_GPIO_Port GPIOC
#define MOTOR_B_IN1_Pin GPIO_PIN_1
#define MOTOR_B_IN1_GPIO_Port GPIOC
#define MPU_INT_Pin GPIO_PIN_0
#define MPU_INT_GPIO_Port GPIOA
#define MPU_INT_EXTI_IRQn EXTI0_IRQn
#define TOF1_XSHUT_Pin GPIO_PIN_1
#define TOF1_XSHUT_GPIO_Port GPIOA
#define TOF2_XSHUT_Pin GPIO_PIN_2
#define TOF2_XSHUT_GPIO_Port GPIOA
#define TOF1_INT_Pin GPIO_PIN_3
#define TOF1_INT_GPIO_Port GPIOA
#define TOF1_INT_EXTI_IRQn EXTI3_IRQn
#define TOF2_INT_Pin GPIO_PIN_4
#define TOF2_INT_GPIO_Port GPIOA
#define TOF2_INT_EXTI_IRQn EXTI4_IRQn
#define APDS_INT_Pin GPIO_PIN_5
#define APDS_INT_GPIO_Port GPIOA
#define APDS_INT_EXTI_IRQn EXTI9_5_IRQn
#define MOTOR_SLEEP_Pin GPIO_PIN_6
#define MOTOR_SLEEP_GPIO_Port GPIOA
#define TOF3_XSHUT_Pin GPIO_PIN_7
#define TOF3_XSHUT_GPIO_Port GPIOA
#define MOTOR_FAULT_Pin GPIO_PIN_5
#define MOTOR_FAULT_GPIO_Port GPIOC
#define TOF3_INT_Pin GPIO_PIN_0
#define TOF3_INT_GPIO_Port GPIOB
#define INT_Pin GPIO_PIN_2
#define INT_GPIO_Port GPIOB
#define INT_EXTI_IRQn EXTI2_IRQn
#define ESP32_RX_Pin GPIO_PIN_10
#define ESP32_RX_GPIO_Port GPIOB
#define ESP32_TX_Pin GPIO_PIN_11
#define ESP32_TX_GPIO_Port GPIOB
#define SERVO1_PWM_Pin GPIO_PIN_14
#define SERVO1_PWM_GPIO_Port GPIOB
#define MOTOR_B_C1_Pin GPIO_PIN_6
#define MOTOR_B_C1_GPIO_Port GPIOC
#define MOTOR_B_C2_Pin GPIO_PIN_7
#define MOTOR_B_C2_GPIO_Port GPIOC
#define MOTOR_A_C1_Pin GPIO_PIN_15
#define MOTOR_A_C1_GPIO_Port GPIOA
#define MOTOR_A_C2_Pin GPIO_PIN_3
#define MOTOR_A_C2_GPIO_Port GPIOB
#define MOTOR_A_IN1_Pin GPIO_PIN_4
#define MOTOR_A_IN1_GPIO_Port GPIOB
#define MOTOR_A_IN2_Pin GPIO_PIN_5
#define MOTOR_A_IN2_GPIO_Port GPIOB
#define NEOPIXEL_Pin GPIO_PIN_9
#define NEOPIXEL_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
