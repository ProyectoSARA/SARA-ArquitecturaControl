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
#include "stm32h7xx_hal.h"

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
#define MUX_S3_Pin GPIO_PIN_4
#define MUX_S3_GPIO_Port GPIOD
#define MUX_S2_Pin GPIO_PIN_5
#define MUX_S2_GPIO_Port GPIOD
#define MUX_S1_Pin GPIO_PIN_6
#define MUX_S1_GPIO_Port GPIOD
#define MUX_S0_Pin GPIO_PIN_7
#define MUX_S0_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */
#define LED_RED_Pin GPIO_PIN_14
#define LED_RED_GPIO_Port GPIOB
//GMP
///* USER CODE BEGIN Private defines */
//typedef struct {
//    uint32_t timestamp;      // Marca de tiempo (ms desde el inicio)
//    uint16_t fsr_left[12];   // Array sensores pie izquierdo
//    uint16_t fsr_right[12];  // Array sensores pie derecho
//    int16_t  accel_xyz[3];   // Acelerómetro X, Y, Z
//    int16_t  gyro_xyz[3];    // Giroscopio X, Y, Z
//} BodyFrame_t;
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
