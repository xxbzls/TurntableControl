/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.h
  * @brief   This file contains all the function prototypes for
  *          the gpio.c file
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
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_GPIO_Init(void);

/* FPGA AB20复位控制：PA1低有效，拉高后释放FPGA复位。 */
#define FPGA_RESET_GPIO_Port GPIOA
#define FPGA_RESET_Pin       GPIO_PIN_1

/* 三路输出使能控制（高电平有效，默认拉低=禁止，由应用按需置高使能）：
   F_INNER_ENABLE_OUT --- PC12
   F_MID_ENABLE_OUT   --- PC11
   F_OUTER_ENABLE_OUT --- PC10 */
#define F_INNER_ENABLE_OUT_GPIO_Port GPIOC
#define F_INNER_ENABLE_OUT_Pin       GPIO_PIN_12
#define F_MID_ENABLE_OUT_GPIO_Port   GPIOC
#define F_MID_ENABLE_OUT_Pin         GPIO_PIN_11
#define F_OUTER_ENABLE_OUT_GPIO_Port GPIOC
#define F_OUTER_ENABLE_OUT_Pin       GPIO_PIN_10

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif
#endif /*__ GPIO_H__ */

