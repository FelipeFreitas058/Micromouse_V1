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
#define M_DRIVER_SLEEP_Pin GPIO_PIN_14
#define M_DRIVER_SLEEP_GPIO_Port GPIOC
#define M2_C1_Pin GPIO_PIN_0
#define M2_C1_GPIO_Port GPIOA
#define M2_C2_Pin GPIO_PIN_1
#define M2_C2_GPIO_Port GPIOA
#define IR_FRONT1_IN_Pin GPIO_PIN_4
#define IR_FRONT1_IN_GPIO_Port GPIOA
#define IR_LEFT_IN_Pin GPIO_PIN_5
#define IR_LEFT_IN_GPIO_Port GPIOA
#define IR_FRONT2_IN_Pin GPIO_PIN_6
#define IR_FRONT2_IN_GPIO_Port GPIOA
#define IR_RIGHT_IN_Pin GPIO_PIN_7
#define IR_RIGHT_IN_GPIO_Port GPIOA
#define M2_OUT1_Pin GPIO_PIN_0
#define M2_OUT1_GPIO_Port GPIOB
#define M2_OUT2_Pin GPIO_PIN_1
#define M2_OUT2_GPIO_Port GPIOB
#define SW1_Pin GPIO_PIN_12
#define SW1_GPIO_Port GPIOB
#define SW2_Pin GPIO_PIN_13
#define SW2_GPIO_Port GPIOB
#define SW3_Pin GPIO_PIN_14
#define SW3_GPIO_Port GPIOB
#define SW4_Pin GPIO_PIN_15
#define SW4_GPIO_Port GPIOB
#define LEDs_IR_OUT_Pin GPIO_PIN_8
#define LEDs_IR_OUT_GPIO_Port GPIOA
#define KEY_Pin GPIO_PIN_12
#define KEY_GPIO_Port GPIOA
#define M1_C2_Pin GPIO_PIN_15
#define M1_C2_GPIO_Port GPIOA
#define M1_C1_Pin GPIO_PIN_3
#define M1_C1_GPIO_Port GPIOB
#define M1_OUT1_Pin GPIO_PIN_4
#define M1_OUT1_GPIO_Port GPIOB
#define M1_OUT2_Pin GPIO_PIN_5
#define M1_OUT2_GPIO_Port GPIOB
#define LED_B_Pin GPIO_PIN_6
#define LED_B_GPIO_Port GPIOB
#define LED_G_Pin GPIO_PIN_7
#define LED_G_GPIO_Port GPIOB
#define LED_R_Pin GPIO_PIN_8
#define LED_R_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
