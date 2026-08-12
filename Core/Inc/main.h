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

/* USER CODE BEGIN Private defines */

/* X轴: DIR=XL9555 P017, PWM=PB8(TIM4_CH3) */
/* EN引脚已废弃（始终使能），硬件EN脚不再由软件控制 */
#define Direction_Pin    GPIO_PIN_13
#define Direction_GPIO_Port GPIOD

/* Y轴: DIR=XL9555 P005(两驱动器DIR并联, Y2反向由DIR线物理对调实现), PWM=PC6(TIM8_CH1, 两驱动器脉冲并联) */
#define Direction2_Pin   GPIO_PIN_9
#define Direction2_GPIO_Port GPIOA

#define Direction_y2_Pin GPIO_PIN_10
#define Direction_y2_GPIO_Port GPIOA

/* Z轴: DIR=XL9555 P008, PWM=PA9(TIM1_CH2) */
#define Direction3_Pin   GPIO_PIN_9
#define Direction3_GPIO_Port GPIOE

/* 电磁阀HC595控制引脚 (保留，当前真空控制链路已不使用) */
#define VALVE_DS_Pin     GPIO_PIN_6
#define VALVE_DS_GPIO_Port  GPIOF
#define VALVE_SCK_Pin    GPIO_PIN_7
#define VALVE_SCK_GPIO_Port GPIOF
#define VALVE_RCK_Pin    GPIO_PIN_8
#define VALVE_RCK_GPIO_Port GPIOF

/* 真空继电器控制引脚（高=关闭，低=吸附） */
#define VACUUM_RELAY_Pin GPIO_PIN_9
#define VACUUM_RELAY_GPIO_Port GPIOF

/* XY轴参考光电输入（NPN常闭，上拉输入，未命中低/命中高） */
#define XY_REF_X_Pin     GPIO_PIN_12
#define XY_REF_X_GPIO_Port GPIOG
#define XY_REF_Y_Pin     GPIO_PIN_13
#define XY_REF_Y_GPIO_Port GPIOG

/* Z轴双参考光电输入（NPN常闭，上拉输入，未命中低/命中高） */
#define Z_REF_UPPER_Pin  GPIO_PIN_4
#define Z_REF_UPPER_GPIO_Port GPIOB
#define Z_REF_LOWER_Pin  GPIO_PIN_5
#define Z_REF_LOWER_GPIO_Port GPIOB

/* Y轴普通限位 P03（纯安全限位，回零仍用 P02；虚拟标识，非真实GPIO） */
#define Y_LIMIT2_Pin     GPIO_PIN_3
#define Y_LIMIT2_GPIO_Port GPIOG

/* X轴左限位 P07（纯安全限位，回零仍用 P00；虚拟标识，非真实GPIO） */
#define X_LEFT_Pin       GPIO_PIN_7
#define X_LEFT_GPIO_Port GPIOG

void SafetyMonitor_OnGpioExti(uint16_t gpio_pin);

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
