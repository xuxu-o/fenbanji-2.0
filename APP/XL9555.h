#ifndef __XL9555_H
#define __XL9555_H

#include "stm32h7xx_hal.h"

#define XL9555_ADDR          (0x20U << 1)
#define XL9555_REG_INPUT0    0x00U
#define XL9555_REG_INPUT1    0x01U
#define XL9555_REG_CONFIG0   0x06U
#define XL9555_REG_CONFIG1   0x07U

/* 光电限位传感器引脚映射（输入芯片 0x20） */
#define XL9555_BIT_X_RIGHT   (1U << 0)   /* P00 - X轴右限位（回零） */
#define XL9555_BIT_Z_LOWER   (1U << 1)   /* P01 - Z轴下限位 */
#define XL9555_BIT_Y_REF     (1U << 2)   /* P02 - Y轴限位（回零） */
#define XL9555_BIT_Y_LIMIT2  (1U << 3)   /* P03 - Y轴普通限位（纯安全，非回零） */
#define XL9555_BIT_Z_UPPER   (1U << 5)   /* P05 - Z轴上限位（回零） */
#define XL9555_BIT_X_LEFT    (1U << 7)   /* P07 - X轴左限位 */

HAL_StatusTypeDef XL9555_Init(void);
HAL_StatusTypeDef XL9555_Read_Input(uint16_t *value);
void XL9555_Process(void);
uint8_t XL9555_ReadPin(uint16_t bit_mask);
void XL9555_UpdateInputCache(uint16_t value);

#endif