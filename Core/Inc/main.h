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
#include "stm32c0xx_hal.h"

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
#define ECHO_TRIG_Pin GPIO_PIN_0
#define ECHO_TRIG_GPIO_Port GPIOA
#define ECHO_IN_Pin GPIO_PIN_6
#define ECHO_IN_GPIO_Port GPIOA
#define ECHO_IN_EXTI_IRQn EXTI4_15_IRQn
#define MOT_EN_Pin GPIO_PIN_7
#define MOT_EN_GPIO_Port GPIOA
#define ENCL_CLK_Pin GPIO_PIN_0
#define ENCL_CLK_GPIO_Port GPIOB
#define ENCL_CLK_EXTI_IRQn EXTI0_1_IRQn
#define ENCL_DT_Pin GPIO_PIN_1
#define ENCL_DT_GPIO_Port GPIOB
#define ENCL_DT_EXTI_IRQn EXTI0_1_IRQn
#define ENCR_CLK_Pin GPIO_PIN_2
#define ENCR_CLK_GPIO_Port GPIOB
#define ENCR_CLK_EXTI_IRQn EXTI2_3_IRQn
#define ESTOP_Pin GPIO_PIN_8
#define ESTOP_GPIO_Port GPIOA
#define ESTOP_EXTI_IRQn EXTI4_15_IRQn
#define LED_FAULT_Pin GPIO_PIN_6
#define LED_FAULT_GPIO_Port GPIOC
#define BUZZER_Pin GPIO_PIN_7
#define BUZZER_GPIO_Port GPIOC
#define BUMP_L_Pin GPIO_PIN_11
#define BUMP_L_GPIO_Port GPIOA
#define BUMP_R_Pin GPIO_PIN_12
#define BUMP_R_GPIO_Port GPIOA
#define BTN_RECOVER_Pin GPIO_PIN_15
#define BTN_RECOVER_GPIO_Port GPIOA
#define ENCR_DT_Pin GPIO_PIN_3
#define ENCR_DT_GPIO_Port GPIOB
#define ENCR_DT_EXTI_IRQn EXTI2_3_IRQn
#define L_STEP_Pin GPIO_PIN_4
#define L_STEP_GPIO_Port GPIOB
#define L_DIR_Pin GPIO_PIN_5
#define L_DIR_GPIO_Port GPIOB
#define R_STEP_Pin GPIO_PIN_6
#define R_STEP_GPIO_Port GPIOB
#define R_DIR_Pin GPIO_PIN_7
#define R_DIR_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
