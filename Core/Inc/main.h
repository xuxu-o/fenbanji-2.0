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

/* 四代机六轴 PUL/DIR 映射统一见 Core/Src/motor.c 的 axis_config[] / s_axis_dir[]；
 * 以下 Direction_* 宏为三代机遗留，业务代码不再引用。 */
/* EN引脚已废弃（始终使能），硬件EN脚不再由软件控制 */
#define Direction_Pin    GPIO_PIN_13
#define Direction_GPIO_Port GPIOD

/* X1 P017 / X2 P016 / Y1 P005 / Y2 P004 / Z1 P001 / Z2 P000，传送带 P003 */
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

/* 真空继电器控制引脚（高=吸附，低=关闭）｜2026-10-12 由 PF11 改到 PF13，再改到 PF14 */
#define VACUUM_RELAY_Pin GPIO_PIN_14
#define VACUUM_RELAY_GPIO_Port GPIOF

/* PF12 转动控制（旋转轴，2026-10-13 极性翻转：低电平=线圈断电=默认姿态，高电平=通电=竖板转动姿态） */
#define PF12_OUTPUT_Pin GPIO_PIN_12
#define PF12_OUTPUT_GPIO_Port GPIOF

/* ==================== 四代机臂2 气阀（S5-A-1 增量，S9-4 按臂化才启用） ====================
 * 臂1：PF14 真空 + PF12 转动（三代机现有，已配）
 * 臂2：PF13 真空 + PF11 转动（本批新增 GPIO 宏，函数按臂化留 S9-4）
 * 极性约定与臂1 一致：真空高=吸附；转动低=断电默认姿态、高=通电竖板姿态。 */
#define VACUUM_RELAY2_Pin        GPIO_PIN_13   /**< 臂2 真空继电器（PF13） */
#define VACUUM_RELAY2_GPIO_Port  GPIOF
#define PF11_OUTPUT_Pin          GPIO_PIN_11   /**< 臂2 转动控制（PF11） */
#define PF11_OUTPUT_GPIO_Port    GPIOF

/* 新物料提示蜂鸣器（低电平鸣叫，高电平关闭） */
#define BUZZER_Pin GPIO_PIN_7
#define BUZZER_GPIO_Port GPIOD

/* 红绿黄三色一体指示灯（低电平点亮，高电平关闭）
 * 硬件接线：红灯=PG11、绿灯=PG9、黄灯=PG10（蜂鸣器仍在 PD7，与三色灯独立） */
#define TRI_LED_RED_Pin          GPIO_PIN_11
#define TRI_LED_RED_GPIO_Port    GPIOG
#define TRI_LED_GREEN_Pin        GPIO_PIN_9
#define TRI_LED_GREEN_GPIO_Port  GPIOG
#define TRI_LED_YELLOW_Pin       GPIO_PIN_10
#define TRI_LED_YELLOW_GPIO_Port GPIOG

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

/* Y轴普通限位 P17（纯安全限位，回零仍用 P16；虚拟标识，非真实GPIO）
 * 2026-11-20：引脚互换后 Y 普通限位在 P17、Y 回零在 P16（原 P03 / P04） */
#define Y_LIMIT2_Pin     GPIO_PIN_3
#define Y_LIMIT2_GPIO_Port GPIOG

/* X轴左限位 P07（纯安全限位，回零用 P03；虚拟标识，非真实GPIO）
 * 2026-11-20：X 回零引脚为 P03（原注释写的 P00 系更早的历史值） */
#define X_LEFT_Pin       GPIO_PIN_7
#define X_LEFT_GPIO_Port GPIOG

/* 四代机臂2限位（虚拟标识，非真实 GPIO，仅作 SafetyMonitor 事件 ID，
 * 数值只要求与现有 6 个不冲突。已占用：3,4,5,6,7,8,9,12,13,14,15，
 * 故臂2 取 0,1,2,10,11 这组空闲值。） */
#define X2_RIGHT_Pin        GPIO_PIN_0
#define X2_RIGHT_GPIO_Port  GPIOG
#define Z2_UPPER_Pin        GPIO_PIN_1
#define Z2_UPPER_GPIO_Port  GPIOB
#define Y2_REF_Pin          GPIO_PIN_2
#define Y2_REF_GPIO_Port    GPIOG
#define Z2_LOWER_Pin        GPIO_PIN_10
#define Z2_LOWER_GPIO_Port  GPIOB
#define Y2_LIMIT_Pin        GPIO_PIN_11
#define Y2_LIMIT_GPIO_Port  GPIOG
#define X2_LEFT_Pin         GPIO_PIN_8
#define X2_LEFT_GPIO_Port   GPIOG

void SafetyMonitor_OnGpioExti(uint16_t gpio_pin);

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
