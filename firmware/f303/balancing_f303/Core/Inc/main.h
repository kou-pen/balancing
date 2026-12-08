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
#include "stm32f3xx_hal.h"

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
#define ADC_IMON_Pin GPIO_PIN_0
#define ADC_IMON_GPIO_Port GPIOA
#define ADC_VBAT_Pin GPIO_PIN_1
#define ADC_VBAT_GPIO_Port GPIOA
#define ADC_DRIVE_BUS_Pin GPIO_PIN_2
#define ADC_DRIVE_BUS_GPIO_Port GPIOA
#define AUX_ADC4_Pin GPIO_PIN_3
#define AUX_ADC4_GPIO_Port GPIOA
#define AUX_ADC5_Pin GPIO_PIN_4
#define AUX_ADC5_GPIO_Port GPIOA
#define AUX_ADC1_Pin GPIO_PIN_5
#define AUX_ADC1_GPIO_Port GPIOA
#define AUX_ADC2_Pin GPIO_PIN_6
#define AUX_ADC2_GPIO_Port GPIOA
#define AUX_ADC3_Pin GPIO_PIN_7
#define AUX_ADC3_GPIO_Port GPIOA
#define LED_STATUS_Pin GPIO_PIN_8
#define LED_STATUS_GPIO_Port GPIOA
#define TPS_FLT_T_N_Pin GPIO_PIN_3
#define TPS_FLT_T_N_GPIO_Port GPIOB
#define TPS_FLT_I_N_Pin GPIO_PIN_4
#define TPS_FLT_I_N_GPIO_Port GPIOB
#define MCU_PRECHARGE_EN_Pin GPIO_PIN_5
#define MCU_PRECHARGE_EN_GPIO_Port GPIOB
#define MCU_MAIN_EN_Pin GPIO_PIN_6
#define MCU_MAIN_EN_GPIO_Port GPIOB
#define ESTOP_OK_Pin GPIO_PIN_7
#define ESTOP_OK_GPIO_Port GPIOB
#define BRAKE_ACTIVE_Pin GPIO_PIN_9
#define BRAKE_ACTIVE_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
