#ifndef UART_DIAG_TEST_USART_H
#define UART_DIAG_TEST_USART_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { uint32_t ErrorCode, counter; } DMA_HandleTypeDef;
typedef struct {
    uint32_t ErrorCode, RxState, gState;
    DMA_HandleTypeDef *hdmarx;
} UART_HandleTypeDef;
typedef struct { uint32_t RSR; } RCC_TypeDef;
extern RCC_TypeDef test_rcc;
#define RCC (&test_rcc)
extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_rx;
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
#define __HAL_DMA_GET_COUNTER(dma) ((dma)->counter)
#define __HAL_DMA_DISABLE_IT(dma, interrupt) ((void)(dma), (void)(interrupt))
#define DMA_IT_HT 1U
#define HAL_UART_ERROR_PE  0x01U
#define HAL_UART_ERROR_NE  0x02U
#define HAL_UART_ERROR_FE  0x04U
#define HAL_UART_ERROR_ORE 0x08U
#define HAL_UART_ERROR_DMA 0x10U

/* Only the unrelated motor/status dependencies of production_uart.c are stubbed. */
#define __PRODUCTION_MOTOR_H__
#define __PRODUCTION_TYPES_H__
#define ARM_COUNT 2U
typedef enum { MOTOR_AXIS_X1, MOTOR_AXIS_Y1, MOTOR_AXIS_Z1 } MotorAxis_t;
#define AxisOf(arm, axis) ((MotorAxis_t)((arm) * 3U + (axis)))
void Production_Motor_GetPosition(MotorAxis_t axis, float *position);
enum { SYS_STATE_STANDBY, SYS_STATE_RUNNING, SYS_STATE_PAUSE,
       SYS_STATE_HOMING, SYS_STATE_ERROR, SYS_STATE_ESTOP };
#endif
