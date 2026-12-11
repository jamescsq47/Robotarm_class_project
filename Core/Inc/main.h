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
#define BOARD_HSE_IN_Pin GPIO_PIN_0
#define BOARD_HSE_IN_GPIO_Port GPIOH
#define BOARD_HSE_OUT_Pin GPIO_PIN_1
#define BOARD_HSE_OUT_GPIO_Port GPIOH
#define ARM_P1_SIG_Pin GPIO_PIN_0
#define ARM_P1_SIG_GPIO_Port GPIOC
#define ARM_P6_SIG_Pin GPIO_PIN_1
#define ARM_P6_SIG_GPIO_Port GPIOC
#define ARM_P2_SIG_Pin GPIO_PIN_3
#define ARM_P2_SIG_GPIO_Port GPIOC
#define MX1919_RIGHT_IN2_IN4_Pin GPIO_PIN_1
#define MX1919_RIGHT_IN2_IN4_GPIO_Port GPIOA
#define ARM_P3_SIG_Pin GPIO_PIN_3
#define ARM_P3_SIG_GPIO_Port GPIOA
#define ARM_P4_SIG_Pin GPIO_PIN_5
#define ARM_P4_SIG_GPIO_Port GPIOA
#define ARM_P5_SIG_Pin GPIO_PIN_4
#define ARM_P5_SIG_GPIO_Port GPIOC
#define MX1919_LEFT_IN1_IN3_Pin GPIO_PIN_0
#define MX1919_LEFT_IN1_IN3_GPIO_Port GPIOB
#define MX1919_LEFT_IN2_IN4_Pin GPIO_PIN_1
#define MX1919_LEFT_IN2_IN4_GPIO_Port GPIOB
#define USBTTL_RXD_Pin GPIO_PIN_10
#define USBTTL_RXD_GPIO_Port GPIOB
#define USBTTL_TXD_Pin GPIO_PIN_11
#define USBTTL_TXD_GPIO_Port GPIOB
#define STLINK_SWDIO_Pin GPIO_PIN_13
#define STLINK_SWDIO_GPIO_Port GPIOA
#define STLINK_SWCLK_Pin GPIO_PIN_14
#define STLINK_SWCLK_GPIO_Port GPIOA
#define MX1919_RIGHT_IN1_IN3_Pin GPIO_PIN_15
#define MX1919_RIGHT_IN1_IN3_GPIO_Port GPIOA
#define RPLIDAR_RXD_Pin GPIO_PIN_10
#define RPLIDAR_RXD_GPIO_Port GPIOC
#define RPLIDAR_TXD_Pin GPIO_PIN_11
#define RPLIDAR_TXD_GPIO_Port GPIOC
#define ZIGBEE_RXD_Pin GPIO_PIN_12
#define ZIGBEE_RXD_GPIO_Port GPIOC
#define ZIGBEE_TXD_Pin GPIO_PIN_2
#define ZIGBEE_TXD_GPIO_Port GPIOD
#define RASPI_GPIO15_RXD_Pin GPIO_PIN_5
#define RASPI_GPIO15_RXD_GPIO_Port GPIOD
#define RASPI_GPIO14_TXD_Pin GPIO_PIN_6
#define RASPI_GPIO14_TXD_GPIO_Port GPIOD
#define MPU6050_SCL_Pin GPIO_PIN_6
#define MPU6050_SCL_GPIO_Port GPIOB
#define MPU6050_SDA_Pin GPIO_PIN_7
#define MPU6050_SDA_GPIO_Port GPIOB
#define BMM150_SDA_Pin GPIO_PIN_0
#define BMM150_SDA_GPIO_Port GPIOF
#define BMM150_SCL_Pin GPIO_PIN_1
#define BMM150_SCL_GPIO_Port GPIOF

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
