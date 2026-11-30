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
#include "stm32f1xx_hal.h"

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
/* 外设句柄（本由 CubeMX 放在 main.c，这里统一 extern 供驱动文件使用） */
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart1;

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_ALARM_Pin GPIO_PIN_13
#define LED_ALARM_GPIO_Port GPIOC
/* 外接 LED（PB0，高电平点亮）。与板载 PC13 同步驱动，接法见 说明.md。 */
#define LED_AUX_Pin GPIO_PIN_0
#define LED_AUX_GPIO_Port GPIOB

/* 软件 I2C（OLED 专用），由 CubeMX 从 .ioc 生成。
   注意：CubeMX 的 F1 GPIO_Output 不认 OD 模式，生成的是推挽，
   需要在 SoftI2C_Init() 里重配为开漏（与 DS18B20 的处理方式相同）。 */
#define OLED_SCL_SW_Pin GPIO_PIN_8
#define OLED_SCL_SW_GPIO_Port GPIOB
#define OLED_SDA_SW_Pin GPIO_PIN_9
#define OLED_SDA_SW_GPIO_Port GPIOB
#define DS18B20_DQ_Pin GPIO_PIN_0
#define DS18B20_DQ_GPIO_Port GPIOA
#define HALL_SPEED_Pin GPIO_PIN_1
#define HALL_SPEED_GPIO_Port GPIOA
#define HALL_SPEED_EXTI_IRQn EXTI1_IRQn
#define BUZZER_PWM_Pin GPIO_PIN_2
#define BUZZER_PWM_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
