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
#define NRF_CE_Pin GPIO_PIN_3
#define NRF_CE_GPIO_Port GPIOE
#define ESTOP_Pin GPIO_PIN_4
#define ESTOP_GPIO_Port GPIOE
#define LEG_FL_Pin GPIO_PIN_5
#define LEG_FL_GPIO_Port GPIOE
#define LEG_FR_Pin GPIO_PIN_6
#define LEG_FR_GPIO_Port GPIOE
#define ARM_ELBOW_Pin GPIO_PIN_8
#define ARM_ELBOW_GPIO_Port GPIOF
#define GRIP_L_Pin GPIO_PIN_9
#define GRIP_L_GPIO_Port GPIOF
#define ENC_RR_A_Pin GPIO_PIN_0
#define ENC_RR_A_GPIO_Port GPIOA
#define ENC_RR_B_Pin GPIO_PIN_1
#define ENC_RR_B_GPIO_Port GPIOA
#define NRF_CSN_Pin GPIO_PIN_4
#define NRF_CSN_GPIO_Port GPIOA
#define NRF_SCK_Pin GPIO_PIN_5
#define NRF_SCK_GPIO_Port GPIOA
#define NRF_MISO_Pin GPIO_PIN_6
#define NRF_MISO_GPIO_Port GPIOA
#define NRF_MOSI_Pin GPIO_PIN_7
#define NRF_MOSI_GPIO_Port GPIOA
#define GRIP_R_PWM_Pin GPIO_PIN_0
#define GRIP_R_PWM_GPIO_Port GPIOB
#define RESET_KEY_Pin GPIO_PIN_1
#define RESET_KEY_GPIO_Port GPIOB
#define N20_IN1_Pin GPIO_PIN_7
#define N20_IN1_GPIO_Port GPIOE
#define N20_IN2_Pin GPIO_PIN_8
#define N20_IN2_GPIO_Port GPIOE
#define M1_IN1_Pin GPIO_PIN_9
#define M1_IN1_GPIO_Port GPIOE
#define N20_LIMIT_LOW_Pin GPIO_PIN_10
#define N20_LIMIT_LOW_GPIO_Port GPIOE
#define M1_IN2_Pin GPIO_PIN_11
#define M1_IN2_GPIO_Port GPIOE
#define N20_LIMIT_HIGH_Pin GPIO_PIN_12
#define N20_LIMIT_HIGH_GPIO_Port GPIOE
#define M2_IN1_Pin GPIO_PIN_13
#define M2_IN1_GPIO_Port GPIOE
#define M2_IN2_Pin GPIO_PIN_14
#define M2_IN2_GPIO_Port GPIOE
#define RELAY_EN_Pin GPIO_PIN_15
#define RELAY_EN_GPIO_Port GPIOE
#define LEG_RL_Pin GPIO_PIN_14
#define LEG_RL_GPIO_Port GPIOB
#define LEG_RR_Pin GPIO_PIN_15
#define LEG_RR_GPIO_Port GPIOB
#define ENC_RL_A_Pin GPIO_PIN_12
#define ENC_RL_A_GPIO_Port GPIOD
#define ENC_RL_B_Pin GPIO_PIN_13
#define ENC_RL_B_GPIO_Port GPIOD
#define M3_IN1_Pin GPIO_PIN_6
#define M3_IN1_GPIO_Port GPIOC
#define M3_IN2_Pin GPIO_PIN_7
#define M3_IN2_GPIO_Port GPIOC
#define M4_IN1_Pin GPIO_PIN_8
#define M4_IN1_GPIO_Port GPIOC
#define M4_IN2_Pin GPIO_PIN_9
#define M4_IN2_GPIO_Port GPIOC
#define ENC_FL_A_Pin GPIO_PIN_15
#define ENC_FL_A_GPIO_Port GPIOA
#define ENC_FL_B_Pin GPIO_PIN_3
#define ENC_FL_B_GPIO_Port GPIOB
#define ENC_FR_A_Pin GPIO_PIN_4
#define ENC_FR_A_GPIO_Port GPIOB
#define ENC_FR_B_Pin GPIO_PIN_5
#define ENC_FR_B_GPIO_Port GPIOB
#define ARM_BASE_Pin GPIO_PIN_8
#define ARM_BASE_GPIO_Port GPIOB
#define ARM_SHOULDER_Pin GPIO_PIN_9
#define ARM_SHOULDER_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
