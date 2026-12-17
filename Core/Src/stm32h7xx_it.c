/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32h7xx_it.c
  * @brief   Interrupt Service Routines.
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

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32h7xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "XL9555.h"
#include "stack_diag.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Leaf sampler: no extra stack frame, no HAL/RTOS calls and no dynamic allocation. */
__asm void StackDiag_SampleMspFromISR(void)
{
  PRESERVE8
  IMPORT stackdiag_msp_limit
  IMPORT stackdiag_msp_minimum
  MRS r0, msp
  LDR r1, =stackdiag_msp_limit
  LDR r2, [r1]
  CMP r2, #0
  BEQ msp_sample_return
  LDR r1, =stackdiag_msp_minimum
  MRS r12, primask
  CPSID i
  LDR r3, [r1]
  CMP r0, r3
  BHS msp_sample_check
  STR r0, [r1]
msp_sample_check
  MSR primask, r12
  CMP r0, r2
  BHS msp_sample_return
  B StackDiag_MspFaultEntry
msp_sample_return
  BX lr
}

__asm void StackDiag_MspFaultEntry(void)
{
  PRESERVE8
  IMPORT StackDiag_RecordCpuFault
  IMPORT StackDiag_EmergencyStackTop
  IMPORT stackdiag_fault_primask
  MRS r0, primask
  LDR r12, =stackdiag_fault_primask
  STR r0, [r12]
  CPSID i
  MRS r3, msp
  MOVS r2, #0
  MOVS r1, #0
  MOVS r0, #2
  LDR r12, =StackDiag_EmergencyStackTop
  MSR msp, r12
  B StackDiag_RecordCpuFault
}

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim12;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern TIM_HandleTypeDef htim6;

/* USER CODE BEGIN EV */
/* 四代机新增 3 路 PUL 定时器句柄（it.c 不 include tim.h，故此处 extern） */
extern TIM_HandleTypeDef htim13;
extern TIM_HandleTypeDef htim14;
extern TIM_HandleTypeDef htim16;
extern TIM_HandleTypeDef htim17;
/* USER CODE END EV */

/******************************************************************************/
/*           Cortex Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
__asm void NMI_Handler(void)
{
  PRESERVE8
  IMPORT StackDiag_RecordCpuFault
  IMPORT StackDiag_EmergencyStackTop
  IMPORT stackdiag_fault_primask
  MRS r0, primask
  LDR r12, =stackdiag_fault_primask
  STR r0, [r12]
  CPSID i
  MOV r1, lr
  MRS r3, msp
  TST r1, #4
  ITE EQ
  MOVEQ r2, r3
  MRSNE r2, psp
  MOVS r0, #7
  LDR r12, =StackDiag_EmergencyStackTop
  MSR msp, r12
  B StackDiag_RecordCpuFault
}

/**
  * @brief This function handles Hard fault interrupt.
  */
__asm void HardFault_Handler(void)
{
  PRESERVE8
  IMPORT StackDiag_RecordCpuFault
  IMPORT StackDiag_EmergencyStackTop
  IMPORT stackdiag_fault_primask
  MRS r0, primask
  LDR r12, =stackdiag_fault_primask
  STR r0, [r12]
  CPSID i
  MOV r1, lr
  MRS r3, msp
  TST r1, #4
  ITE EQ
  MOVEQ r2, r3
  MRSNE r2, psp
  MOVS r0, #3
  LDR r12, =StackDiag_EmergencyStackTop
  MSR msp, r12
  B StackDiag_RecordCpuFault
}

/**
  * @brief This function handles Memory management fault.
  */
__asm void MemManage_Handler(void)
{
  PRESERVE8
  IMPORT StackDiag_RecordCpuFault
  IMPORT StackDiag_EmergencyStackTop
  IMPORT stackdiag_fault_primask
  MRS r0, primask
  LDR r12, =stackdiag_fault_primask
  STR r0, [r12]
  CPSID i
  MOV r1, lr
  MRS r3, msp
  TST r1, #4
  ITE EQ
  MOVEQ r2, r3
  MRSNE r2, psp
  MOVS r0, #4
  LDR r12, =StackDiag_EmergencyStackTop
  MSR msp, r12
  B StackDiag_RecordCpuFault
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
__asm void BusFault_Handler(void)
{
  PRESERVE8
  IMPORT StackDiag_RecordCpuFault
  IMPORT StackDiag_EmergencyStackTop
  IMPORT stackdiag_fault_primask
  MRS r0, primask
  LDR r12, =stackdiag_fault_primask
  STR r0, [r12]
  CPSID i
  MOV r1, lr
  MRS r3, msp
  TST r1, #4
  ITE EQ
  MOVEQ r2, r3
  MRSNE r2, psp
  MOVS r0, #5
  LDR r12, =StackDiag_EmergencyStackTop
  MSR msp, r12
  B StackDiag_RecordCpuFault
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
__asm void UsageFault_Handler(void)
{
  PRESERVE8
  IMPORT StackDiag_RecordCpuFault
  IMPORT StackDiag_EmergencyStackTop
  IMPORT stackdiag_fault_primask
  MRS r0, primask
  LDR r12, =stackdiag_fault_primask
  STR r0, [r12]
  CPSID i
  MOV r1, lr
  MRS r3, msp
  TST r1, #4
  ITE EQ
  MOVEQ r2, r3
  MRSNE r2, psp
  MOVS r0, #6
  LDR r12, =StackDiag_EmergencyStackTop
  MSR msp, r12
  B StackDiag_RecordCpuFault
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/******************************************************************************/
/* STM32H7xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32h7xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles EXTI line4 interrupt.
  */
void EXTI4_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN EXTI4_IRQn 0 */

  /* USER CODE END EXTI4_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_4);
  /* USER CODE BEGIN EXTI4_IRQn 1 */

  /* USER CODE END EXTI4_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream6 global interrupt.
  */
void DMA1_Stream6_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN DMA1_Stream6_IRQn 0 */

  /* USER CODE END DMA1_Stream6_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart2_rx);
  /* USER CODE BEGIN DMA1_Stream6_IRQn 1 */

  /* USER CODE END DMA1_Stream6_IRQn 1 */
}

/**
  * @brief This function handles EXTI line[9:5] interrupts.
  */
void EXTI9_5_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN EXTI9_5_IRQn 0 */

  /* USER CODE END EXTI9_5_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_5);
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_8);
  /* USER CODE BEGIN EXTI9_5_IRQn 1 */

  /* USER CODE END EXTI9_5_IRQn 1 */
}

/**
  * @brief This function handles TIM1 update interrupt.
  */
void TIM1_UP_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN TIM1_UP_IRQn 0 */

  /* USER CODE END TIM1_UP_IRQn 0 */
  HAL_TIM_IRQHandler(&htim1);
  /* USER CODE BEGIN TIM1_UP_IRQn 1 */

  /* USER CODE END TIM1_UP_IRQn 1 */
}

/**
  * @brief This function handles TIM3 global interrupt.
  */
void TIM3_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN TIM3_IRQn 0 */

  /* USER CODE END TIM3_IRQn 0 */
  HAL_TIM_IRQHandler(&htim3);
  /* USER CODE BEGIN TIM3_IRQn 1 */

  /* USER CODE END TIM3_IRQn 1 */
}

/**
  * @brief This function handles TIM4 global interrupt.
  */
void TIM4_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN TIM4_IRQn 0 */

  /* USER CODE END TIM4_IRQn 0 */
  HAL_TIM_IRQHandler(&htim4);
  /* USER CODE BEGIN TIM4_IRQn 1 */

  /* USER CODE END TIM4_IRQn 1 */
}

/**
  * @brief This function handles USART2 global interrupt.
  */
void USART2_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN USART2_IRQn 0 */

  /* USER CODE END USART2_IRQn 0 */
  HAL_UART_IRQHandler(&huart2);
  /* USER CODE BEGIN USART2_IRQn 1 */

  /* USER CODE END USART2_IRQn 1 */
}

/**
  * @brief This function handles USART3 global interrupt.
  */
void USART3_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN USART3_IRQn 0 */

  /* USER CODE END USART3_IRQn 0 */
  HAL_UART_IRQHandler(&huart3);
  /* USER CODE BEGIN USART3_IRQn 1 */

  /* USER CODE END USART3_IRQn 1 */
}

/**
  * @brief This function handles EXTI line[15:10] interrupts.
  */
void EXTI15_10_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN EXTI15_10_IRQn 0 */

  /* USER CODE END EXTI15_10_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_12);
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13);
  /* USER CODE BEGIN EXTI15_10_IRQn 1 */

  /* USER CODE END EXTI15_10_IRQn 1 */
}

/**
  * @brief This function handles TIM8 break interrupt and TIM12 global interrupt.
  */
void TIM8_BRK_TIM12_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN TIM8_BRK_TIM12_IRQn 0 */

  /* USER CODE END TIM8_BRK_TIM12_IRQn 0 */
  HAL_TIM_IRQHandler(&htim8);
  HAL_TIM_IRQHandler(&htim12);
  /* USER CODE BEGIN TIM8_BRK_TIM12_IRQn 1 */

  /* USER CODE END TIM8_BRK_TIM12_IRQn 1 */
}

/**
  * @brief This function handles TIM8 update interrupt and TIM13 global interrupt.
  */
void TIM8_UP_TIM13_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN TIM8_UP_TIM13_IRQn 0 */

  /* USER CODE END TIM8_UP_TIM13_IRQn 0 */
  HAL_TIM_IRQHandler(&htim8);
  /* USER CODE BEGIN TIM8_UP_TIM13_IRQn 1 */
  /* TIM8(Y1) 与 TIM13(Y2) 共享本向量；两者 ARR 独立，只需补分发，不影响异速 */
  HAL_TIM_IRQHandler(&htim13);
  /* USER CODE END TIM8_UP_TIM13_IRQn 1 */
}

/**
  * @brief This function handles TIM8 trigger/commutation and TIM14 interrupts.
  */
void TIM8_TRG_COM_TIM14_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  HAL_TIM_IRQHandler(&htim14);
}

/**
  * @brief This function handles DMA1 stream7 global interrupt.
  */
void DMA1_Stream7_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN DMA1_Stream7_IRQn 0 */

  /* USER CODE END DMA1_Stream7_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart2_tx);
  /* USER CODE BEGIN DMA1_Stream7_IRQn 1 */

  /* USER CODE END DMA1_Stream7_IRQn 1 */
}

/**
  * @brief This function handles TIM6 global interrupt, DAC1_CH1 and DAC1_CH2 underrun error interrupts.
  */
void TIM6_DAC_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  /* USER CODE BEGIN TIM6_DAC_IRQn 0 */

  /* USER CODE END TIM6_DAC_IRQn 0 */
  HAL_TIM_IRQHandler(&htim6);
  /* USER CODE BEGIN TIM6_DAC_IRQn 1 */

  /* USER CODE END TIM6_DAC_IRQn 1 */
}

/* USER CODE BEGIN 1 */
/* 四代机新增：TIM16(X1) / TIM17(X2) 更新中断，转发到公共轴回调 */
void TIM16_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  HAL_TIM_IRQHandler(&htim16);
}

void TIM17_IRQHandler(void)
{
  StackDiag_SampleMspFromISR();
  HAL_TIM_IRQHandler(&htim17);
}

/**
  * @brief  XL9555 INT 中断处理：只置"有变化"标志，不做任何 I2C 访问
  * @note   XL9555 INT 引脚接 PC8，任意输入变化都会触发中断（低电平有效）。
  *         [改] 原来在中断里直接读 I2C（XL9555_Read_Input，超时 100ms）并派发事件；
  *         一旦 PC8 被噪声/接线打成高频，中断就会不停跑阻塞 I2C，
  *         把 SysTick 和所有任务饿死（实测：电机一转 HAL tick 就停）。
  *         现改为：中断只通知，真正的 I2C 读 + 边沿检测 + 事件派发
  *         统一在任务上下文里做（XL9555_Process，freertos.c StartTask02 每 10ms）。
  */
static void XL9555_INT_Handler(void)
{
    XL9555_NotifyInt();
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  switch (GPIO_Pin) {
    case GPIO_PIN_8:  /* PC8 - XL9555 INT 引脚 */
      XL9555_INT_Handler();
      break;
    case XY_REF_X_Pin:
    case XY_REF_Y_Pin:
    case Z_REF_UPPER_Pin:
    case Z_REF_LOWER_Pin:
      SafetyMonitor_OnGpioExti(GPIO_Pin);
      break;
    default:
      break;
  }
}

/* USER CODE END 1 */
