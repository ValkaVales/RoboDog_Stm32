/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "MotorState/motor_state.h"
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
#define ButtonLeft_Pin GPIO_PIN_2
#define ButtonLeft_GPIO_Port GPIOE
#define Button01_Pin GPIO_PIN_3
#define Button01_GPIO_Port GPIOE
#define ButtonRight_Pin GPIO_PIN_4
#define ButtonRight_GPIO_Port GPIOE
#define ButtonOk_Pin GPIO_PIN_5
#define ButtonOk_GPIO_Port GPIOE
#define LED0_Pin GPIO_PIN_1
#define LED0_GPIO_Port GPIOA
#define Button02_Pin GPIO_PIN_5
#define Button02_GPIO_Port GPIOC
#define LCD_Reset_Pin GPIO_PIN_0
#define LCD_Reset_GPIO_Port GPIOB
#define LCD_DC_Pin GPIO_PIN_1
#define LCD_DC_GPIO_Port GPIOB
#define LCD_CS_Pin GPIO_PIN_12
#define LCD_CS_GPIO_Port GPIOB
#define Can1RX_Pin GPIO_PIN_11
#define Can1RX_GPIO_Port GPIOA
#define Can1TX_Pin GPIO_PIN_12
#define Can1TX_GPIO_Port GPIOA
#define Mt6701_CS_Pin GPIO_PIN_12
#define Mt6701_CS_GPIO_Port GPIOC
#define Can2RX_Pin GPIO_PIN_5
#define Can2RX_GPIO_Port GPIOB
#define Can2TX_Pin GPIO_PIN_6
#define Can2TX_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
