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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define E_stop_Pin GPIO_PIN_0
#define E_stop_GPIO_Port GPIOA
#define E_stop_EXTI_IRQn EXTI0_IRQn
#define flash_CS_off_Pin GPIO_PIN_0
#define flash_CS_off_GPIO_Port GPIOB
#define ENA_M3R_Pin GPIO_PIN_0
#define ENA_M3R_GPIO_Port GPIOG
#define ENA_MR2_Pin GPIO_PIN_1
#define ENA_MR2_GPIO_Port GPIOG
#define ENA_MR1_Pin GPIO_PIN_7
#define ENA_MR1_GPIO_Port GPIOE
#define DIR_MR1_Pin GPIO_PIN_8
#define DIR_MR1_GPIO_Port GPIOE
#define DIR_MR2_Pin GPIO_PIN_10
#define DIR_MR2_GPIO_Port GPIOE
#define DIR_MR3_Pin GPIO_PIN_12
#define DIR_MR3_GPIO_Port GPIOE
#define CS_ML1_Pin GPIO_PIN_12
#define CS_ML1_GPIO_Port GPIOB
#define CS_ML3_Pin GPIO_PIN_8
#define CS_ML3_GPIO_Port GPIOD
#define CS_ML2_Pin GPIO_PIN_9
#define CS_ML2_GPIO_Port GPIOD
#define ENA_ML1_Pin GPIO_PIN_10
#define ENA_ML1_GPIO_Port GPIOD
#define DIR_ML1_Pin GPIO_PIN_11
#define DIR_ML1_GPIO_Port GPIOD
#define DIR_ML3_Pin GPIO_PIN_15
#define DIR_ML3_GPIO_Port GPIOD
#define DIR_ML2_Pin GPIO_PIN_2
#define DIR_ML2_GPIO_Port GPIOG
#define ENA_ML2_Pin GPIO_PIN_3
#define ENA_ML2_GPIO_Port GPIOG
#define ENA_ML3_Pin GPIO_PIN_4
#define ENA_ML3_GPIO_Port GPIOG
#define CS_MR3_Pin GPIO_PIN_15
#define CS_MR3_GPIO_Port GPIOG
#define CS_MR1_Pin GPIO_PIN_6
#define CS_MR1_GPIO_Port GPIOB
#define CS_MR2_Pin GPIO_PIN_7
#define CS_MR2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
