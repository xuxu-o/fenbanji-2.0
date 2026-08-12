#ifndef XL9555_OUTPUT_H
#define XL9555_OUTPUT_H

#include "stm32h7xx_hal.h"

/* A2:A1:A0 = 0:0:1, so the 7-bit I2C address is 0x21. */
#define XL9555_OUTPUT_I2C_ADDR       (0x21U << 1)

/* Bit mapping: bit 0..7 = P00..P07, bit 8..15 = P10..P17. */
#define XL9555_PIN_P00               (1U << 0)
#define XL9555_PIN_P01               (1U << 1)
#define XL9555_PIN_P02               (1U << 2)
#define XL9555_PIN_P03               (1U << 3)
#define XL9555_PIN_P04               (1U << 4)
#define XL9555_PIN_P05               (1U << 5)
#define XL9555_PIN_P06               (1U << 6)
#define XL9555_PIN_P07               (1U << 7)
#define XL9555_PIN_P10               (1U << 8)
#define XL9555_PIN_P11               (1U << 9)
#define XL9555_PIN_P12               (1U << 10)
#define XL9555_PIN_P13               (1U << 11)
#define XL9555_PIN_P14               (1U << 12)
#define XL9555_PIN_P15               (1U << 13)
#define XL9555_PIN_P16               (1U << 14)
#define XL9555_PIN_P17               (1U << 15)

HAL_StatusTypeDef XL9555_Output_IsReady(void);
HAL_StatusTypeDef XL9555_Output_Init(uint16_t initial_value);
HAL_StatusTypeDef XL9555_Output_Write(uint16_t value);
HAL_StatusTypeDef XL9555_Output_WritePin(uint8_t port,
                                         uint8_t pin,
                                         GPIO_PinState state);
HAL_StatusTypeDef XL9555_Output_ReadLatch(uint16_t *value);
HAL_StatusTypeDef XL9555_Output_ReadPins(uint16_t *value);

#endif
