/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "XL9555.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "sorting_state_machine.h"
#include "production_uart.h"
#include "uart_ring.h"
#include "uart_app.h"
#include "modbus_sensor.h"
#include "rival_protocol.h"
#include "zone_manager.h"
#include "mydefine.h"
#include "iwdg.h"
#include "xl9555_output.h"
#include "XL9555.h"
#include "tim.h"
#include "stack_diag.h"
#include "timers.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern SortingStateMachine_t g_state_machine[ARM_COUNT];
extern void SafetyMonitor_TaskBody(void);  /* 定义在 main.c */
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow1,
};
/* Definitions for StateMachine */
osThreadId_t StateMachineHandle;
const osThreadAttr_t StateMachine_attributes = {
  .name = "StateMachine",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal2,
};
/* Definitions for UART_RX */
osThreadId_t UART_RXHandle;
const osThreadAttr_t UART_RX_attributes = {
  .name = "UART_RX",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal1,
};
/* Definitions for SafetyMonitor */
osThreadId_t SafetyMonitorHandle;
const osThreadAttr_t SafetyMonitor_attributes = {
  .name = "SafetyMonitor",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal2,
};

/* No new task or heap allocation: the watchdog task samples existing stacks. */
static StackDiag_t stack_diag;
static StackDiagFault_t fault_diag;
static TaskHandle_t stack_task_handles[STACK_DIAG_TASK_COUNT];
static volatile uint8_t stack_motion_blocked;
typedef char StackDiagSizeCheck[(sizeof(StackDiag_t) == 116U) ? 1 : -1];
typedef char StackFaultSizeCheck[(sizeof(StackDiagFault_t) == 112U) ? 1 : -1];
extern uint32_t StackDiag_MspBottom[], StackDiag_MspTop[];
/* Read by the leaf assembly ISR sampler; zero limit means not armed. */
volatile uint32_t stackdiag_msp_limit;
volatile uint32_t stackdiag_msp_minimum;
volatile uint32_t stackdiag_fault_primask;
static volatile uint8_t fault_recording;
static TaskHandle_t overflow_task_override;

/* CPU fault data uses BKP0..19, task context BKP20..29, lock BKP30. */
#define STACK_BACKUP_MAGIC    0x53544B31UL
#define STACK_CONTEXT_MAGIC   0x53544B32UL
#define FAULT_BACKUP_MAGIC    0x53544632UL
#define STACK_BACKUP_CHECK    0x76F60001UL
#define STACK_BACKUP_BLOCKED  0x6C617463UL
#define MSP_GUARD_WORD        0xE25AE25AUL
#define MSP_GUARD_BYTES       32U

static uint32_t FaultBackupChecksum(void) {
  volatile uint32_t *registers = (volatile uint32_t *)((uint32_t)&RTC->BKP0R);
  uint32_t index, checksum = 0x76F60002UL ^ RTC->BKP19R;
  for (index = 1U; index <= 17U; index++) {
    checksum ^= registers[index];
  }
  return checksum;
}

static uint32_t MspMinFree(void) {
  uint32_t bottom = (uint32_t)StackDiag_MspBottom;
  if (stackdiag_msp_limit == 0U) {
    return STACK_DIAG_UNKNOWN;
  }
  return (stackdiag_msp_minimum > bottom) ? stackdiag_msp_minimum - bottom : 0U;
}

static uint32_t MspGuardState(void) {
  volatile uint32_t *guard = StackDiag_MspBottom;
  uint32_t index;
  if (stackdiag_msp_limit == 0U) {
    return 0U;
  }
  if (stackdiag_msp_minimum < stackdiag_msp_limit) {
    return 2U;
  }
  for (index = 0U; index < MSP_GUARD_BYTES / sizeof(uint32_t); index++) {
    if (guard[index] != (MSP_GUARD_WORD ^ index)) {
      return 2U;
    }
  }
  return 1U;
}

static uint32_t StackBackupChecksum(void) {
  return STACK_BACKUP_CHECK ^ RTC->BKP21R ^ RTC->BKP22R ^ RTC->BKP23R ^
         RTC->BKP24R ^ RTC->BKP25R ^ RTC->BKP26R ^ RTC->BKP27R ^ RTC->BKP28R;
}

void StackDiag_InitBoot(void) {
  uint32_t task;
  /* APB access to backup registers does not need a running RTC calendar. */
  __HAL_RCC_RTC_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();
  /* Bounded wait; no HAL tick-dependent timeout in the fault path. */
  for (task = 0U; task < 32U && (PWR->CR1 & PWR_CR1_DBP) == 0U; task++) {
    __NOP();
  }
  memset(&stack_diag, 0, sizeof(stack_diag));
  memset(&fault_diag, 0, sizeof(fault_diag));
  stack_diag.version = 2U;
  stack_diag.task_count = STACK_DIAG_TASK_COUNT;
  stack_diag.check_mode = configCHECK_FOR_STACK_OVERFLOW;
  stack_diag.reset_flags = RCC->RSR; /* before main clears the reset source */
  stack_diag.overflow_task_id = 0xFFU;
  stack_diag.overflow_last_min_free = STACK_DIAG_UNKNOWN;
  fault_diag.version = 2U;
  fault_diag.page = 1U;
  fault_diag.reset_flags = stack_diag.reset_flags;
  fault_diag.msp_bottom = (uint32_t)StackDiag_MspBottom;
  fault_diag.msp_top = (uint32_t)StackDiag_MspTop;
  fault_diag.msp_total_bytes = fault_diag.msp_top - fault_diag.msp_bottom;
  fault_diag.msp_min_free_bytes = STACK_DIAG_UNKNOWN;
  fault_diag.fault_msp_min_free = STACK_DIAG_UNKNOWN;
  fault_diag.pc = fault_diag.lr = fault_diag.xpsr = STACK_DIAG_UNKNOWN;
  fault_diag.mmfar = fault_diag.bfar = STACK_DIAG_UNKNOWN;
  fault_diag.task_id = 0xFFU;
  stack_diag.tasks[0].total_bytes = defaultTask_attributes.stack_size;
  stack_diag.tasks[1].total_bytes = StateMachine_attributes.stack_size;
  stack_diag.tasks[2].total_bytes = UART_RX_attributes.stack_size;
  stack_diag.tasks[3].total_bytes = SafetyMonitor_attributes.stack_size;
  stack_diag.tasks[4].total_bytes = configMINIMAL_STACK_SIZE * sizeof(StackType_t);
  stack_diag.tasks[5].total_bytes = configTIMER_TASK_STACK_DEPTH * sizeof(StackType_t);
  for (task = 0U; task < STACK_DIAG_TASK_COUNT; task++) {
    stack_diag.tasks[task].min_free_bytes = STACK_DIAG_UNKNOWN;
    stack_diag.tasks[task].max_used_bytes = STACK_DIAG_UNKNOWN;
  }
  if ((RTC->BKP20R == STACK_BACKUP_MAGIC || RTC->BKP20R == STACK_CONTEXT_MAGIC) &&
      RTC->BKP29R == StackBackupChecksum()) {
    stack_diag.overflow_record_valid = (RTC->BKP20R == STACK_BACKUP_MAGIC) ? 1U : 0U;
    stack_diag.overflow_task_id = (uint8_t)RTC->BKP21R;
    stack_diag.overflow_task_handle = RTC->BKP22R;
    stack_diag.overflow_tick = RTC->BKP23R;
    stack_diag.overflow_psp = RTC->BKP24R;
    stack_diag.overflow_msp = RTC->BKP25R;
    stack_diag.overflow_basepri = RTC->BKP26R;
    stack_diag.overflow_primask = RTC->BKP27R;
    stack_diag.overflow_last_min_free = RTC->BKP28R;
    fault_diag.task_handle = RTC->BKP22R;
    fault_diag.task_id = (uint8_t)RTC->BKP21R;
    if (stack_diag.overflow_record_valid) {
      fault_diag.record_valid = 1U; /* legacy v1 overflow; no CPU frame available */
      fault_diag.fault_kind = STACK_FAULT_TASK;
      fault_diag.fault_tick = RTC->BKP23R;
      fault_diag.msp = RTC->BKP25R;
      fault_diag.psp = RTC->BKP24R;
    }
  }
  if (RTC->BKP0R == FAULT_BACKUP_MAGIC && RTC->BKP18R == FaultBackupChecksum()) {
    fault_diag.record_valid = 1U;
    fault_diag.fault_kind = (uint8_t)RTC->BKP1R;
    fault_diag.fault_tick = RTC->BKP2R;
    fault_diag.exc_return = RTC->BKP3R;
    fault_diag.fault_sp = RTC->BKP4R;
    fault_diag.pc = RTC->BKP5R;
    fault_diag.lr = RTC->BKP6R;
    fault_diag.xpsr = RTC->BKP7R;
    fault_diag.cfsr = RTC->BKP8R;
    fault_diag.hfsr = RTC->BKP9R;
    fault_diag.mmfar = RTC->BKP10R;
    fault_diag.bfar = RTC->BKP11R;
    fault_diag.msp = RTC->BKP12R;
    fault_diag.psp = RTC->BKP13R;
    fault_diag.basepri = RTC->BKP14R;
    fault_diag.primask = RTC->BKP15R;
    fault_diag.valid_fields = RTC->BKP16R;
    fault_diag.fault_msp_min_free = RTC->BKP17R;
    fault_diag.guard_at_fault = (uint8_t)RTC->BKP19R;
  }
  /* Even a damaged record must not release a committed motion lock. */
  stack_motion_blocked = (RTC->BKP30R == STACK_BACKUP_BLOCKED) ? 1U : 0U;
  stack_diag.motion_blocked = stack_motion_blocked;
  fault_diag.motion_blocked = stack_motion_blocked;
}

void StackDiag_InitMspGuard(void) {
  volatile uint32_t *guard = StackDiag_MspBottom;
  uint32_t index, current_msp = __get_MSP();
  /* Only fill the bottom 32 bytes, never overwrite live startup stack frames. */
  if (current_msp <= (uint32_t)StackDiag_MspBottom + MSP_GUARD_BYTES) {
    StackDiag_MspFaultEntry();
  }
  for (index = 0U; index < MSP_GUARD_BYTES / sizeof(uint32_t); index++) {
    guard[index] = MSP_GUARD_WORD ^ index;
  }
  stackdiag_msp_minimum = current_msp;
  __DSB();
  stackdiag_msp_limit = (uint32_t)StackDiag_MspBottom + MSP_GUARD_BYTES;
}

void StackDiag_Sample(void) {
  uint32_t task, free_bytes, primask;
  if (osKernelGetState() != osKernelRunning) {
    return;
  }
  if (MspGuardState() == 2U) {
    StackDiag_MspFaultEntry();
  }
  stack_task_handles[0] = (TaskHandle_t)defaultTaskHandle;
  stack_task_handles[1] = (TaskHandle_t)StateMachineHandle;
  stack_task_handles[2] = (TaskHandle_t)UART_RXHandle;
  stack_task_handles[3] = (TaskHandle_t)SafetyMonitorHandle;
  stack_task_handles[4] = xTaskGetIdleTaskHandle();
  stack_task_handles[5] = xTimerGetTimerDaemonTaskHandle();
  for (task = 0U; task < STACK_DIAG_TASK_COUNT; task++) {
    if (stack_task_handles[task] == NULL) {
      continue;
    }
    /* The scan runs with interrupts enabled; only publish three words atomically. */
    free_bytes = (uint32_t)uxTaskGetStackHighWaterMark(stack_task_handles[task]) * sizeof(StackType_t);
    primask = __get_PRIMASK();
    __disable_irq();
    stack_diag.tasks[task].min_free_bytes = free_bytes;
    stack_diag.tasks[task].max_used_bytes = (free_bytes <= stack_diag.tasks[task].total_bytes)
                                        ? stack_diag.tasks[task].total_bytes - free_bytes
                                        : STACK_DIAG_UNKNOWN;
    stack_diag.sampled_task_mask |= (uint8_t)(1U << task);
    __set_PRIMASK(primask);
  }
  stack_diag.sample_tick = HAL_GetTick();
  fault_diag.sample_tick = stack_diag.sample_tick;
  fault_diag.msp_min_free_bytes = MspMinFree();
  fault_diag.guard_state = MspGuardState();
  if (stackdiag_msp_limit != 0U) {
    fault_diag.guard_word0 = StackDiag_MspBottom[0];
    fault_diag.guard_word1 = StackDiag_MspBottom[1];
  }
}

void StackDiag_GetSnapshot(StackDiag_t *snapshot) {
  uint32_t primask;
  if (snapshot == NULL) {
    return;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  *snapshot = stack_diag; /* RAM only; does not resample stacks or access I2C */
  __set_PRIMASK(primask);
}

void StackDiag_GetFaultSnapshot(StackDiagFault_t *snapshot) {
  uint32_t primask;
  if (snapshot == NULL) {
    return;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  *snapshot = fault_diag;
  __set_PRIMASK(primask);
}

uint8_t StackDiag_FaultCode(void) {
  if (fault_diag.fault_kind == STACK_FAULT_TASK) {
    return ERROR_STACK_OVERFLOW;
  }
  return (fault_diag.fault_kind == STACK_FAULT_MSP) ? ERROR_MSP_STACK : ERROR_CPU_FAULT;
}

uint8_t StackDiag_MotionBlocked(void) {
  return stack_motion_blocked;
}

void StackDiag_AcknowledgeOverflow(void) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  RTC->BKP30R = 0U;
  stack_motion_blocked = 0U;
  stack_diag.motion_blocked = 0U;
  fault_diag.motion_blocked = 0U;
  __DSB();
  __set_PRIMASK(primask);
  /* The overflow record itself remains available to 0x76 after device reset. */
}

static void StopFaultPulses(void) {
  /* Raw registers only: no potentially locked or corrupted HAL handles. */
#define STOP_PULSE_TIMER(timer) do { \
  (timer)->CCER = 0U; \
  (timer)->DIER = 0U; \
  (timer)->CR1 &= ~TIM_CR1_CEN; \
} while (0)
  STOP_PULSE_TIMER(TIM16);
  STOP_PULSE_TIMER(TIM17);
  STOP_PULSE_TIMER(TIM8);
  STOP_PULSE_TIMER(TIM13);
  STOP_PULSE_TIMER(TIM3);
  STOP_PULSE_TIMER(TIM14);
  STOP_PULSE_TIMER(TIM4);
#undef STOP_PULSE_TIMER
  __DSB();
}

static uint8_t FaultFrameReadable(uint32_t address, uint32_t size) {
  if ((address & 3U) != 0U) {
    return 0U;
  }
  /* H743 on-chip RAM only. Bounds also prevent wraparound and flash/peripheral reads. */
  return ((address >= 0x20000000UL && address <= 0x20020000UL - size) ||
          (address >= 0x24000000UL && address <= 0x24080000UL - size) ||
          (address >= 0x30000000UL && address <= 0x30048000UL - size) ||
          (address >= 0x38000000UL && address <= 0x38010000UL - size)) ? 1U : 0U;
}

void StackDiag_RecordCpuFault(uint32_t kind, uint32_t exc_return, uint32_t fault_sp,
                            uint32_t original_msp) {
  uint32_t task, task_id = 0xFFU, min_free = STACK_DIAG_UNKNOWN;
  uint32_t frame_offset;
  uint32_t primask = (kind == STACK_FAULT_TASK) ? __get_PRIMASK() : stackdiag_fault_primask;
  TaskHandle_t task_handle;
  volatile uint32_t *frame;
  __disable_irq();
  stack_motion_blocked = 1U;
  StopFaultPulses();
  if (fault_recording) {
    NVIC_SystemReset(); /* recursive fault: never retry reading a broken frame */
    for (;;) { __NOP(); }
  }
  fault_recording = 1U;
  /* Works even for faults before StackDiag_InitBoot; no tick-based wait. */
  __HAL_RCC_RTC_CLK_ENABLE();
  SET_BIT(PWR->CR1, PWR_CR1_DBP);
  for (task = 0U; task < 32U && (PWR->CR1 & PWR_CR1_DBP) == 0U; task++) {
    __NOP();
  }
  RTC->BKP30R = STACK_BACKUP_BLOCKED;
  RTC->BKP0R = RTC->BKP20R = 0U;
  /* This API only reads pxCurrentTCB; do not dereference the TCB or task name. */
  task_handle = (kind == STACK_FAULT_TASK) ? overflow_task_override : xTaskGetCurrentTaskHandle();
  for (task = 0U; task < STACK_DIAG_TASK_COUNT; task++) {
    if (task_handle != NULL && task_handle == stack_task_handles[task]) {
      task_id = task + 1U;
      min_free = stack_diag.tasks[task].min_free_bytes;
      break;
    }
  }
  fault_diag.fault_kind = (uint8_t)kind;
  fault_diag.fault_tick = HAL_GetTick();
  fault_diag.exc_return = exc_return;
  fault_diag.fault_sp = fault_sp;
  fault_diag.msp = original_msp;
  fault_diag.psp = __get_PSP();
  fault_diag.basepri = __get_BASEPRI();
  fault_diag.primask = primask;
  fault_diag.task_id = (uint8_t)task_id;
  fault_diag.task_handle = (uint32_t)task_handle;
  fault_diag.cfsr = SCB->CFSR;
  fault_diag.hfsr = SCB->HFSR;
  fault_diag.pc = fault_diag.lr = fault_diag.xpsr = STACK_DIAG_UNKNOWN;
  fault_diag.mmfar = fault_diag.bfar = STACK_DIAG_UNKNOWN;
  fault_diag.valid_fields = 0U;
  fault_diag.fault_msp_min_free = MspMinFree();
  fault_diag.guard_at_fault = (uint8_t)MspGuardState();
  if (fault_diag.cfsr & SCB_CFSR_BFARVALID_Msk) {
    fault_diag.bfar = SCB->BFAR;
    fault_diag.valid_fields |= 2U;
  }
  if (fault_diag.cfsr & SCB_CFSR_MMARVALID_Msk) {
    fault_diag.mmfar = SCB->MMFAR;
    fault_diag.valid_fields |= 4U;
  }
  /* Stacking/lazy-FPU failures mean the exception frame may be incomplete. */
  frame_offset = (exc_return & 0x10U) ? 0U : 18U;
  if ((exc_return == 0xFFFFFFF1UL || exc_return == 0xFFFFFFF9UL ||
       exc_return == 0xFFFFFFFDUL || exc_return == 0xFFFFFFE1UL ||
       exc_return == 0xFFFFFFE9UL || exc_return == 0xFFFFFFEDUL) &&
      (fault_diag.cfsr & (SCB_CFSR_MSTKERR_Msk | SCB_CFSR_MUNSTKERR_Msk |
                         SCB_CFSR_MLSPERR_Msk | SCB_CFSR_STKERR_Msk |
                         SCB_CFSR_UNSTKERR_Msk | SCB_CFSR_LSPERR_Msk)) == 0U &&
      FaultFrameReadable(fault_sp, (frame_offset + 8U) * sizeof(uint32_t))) {
    frame = (volatile uint32_t *)fault_sp + frame_offset;
    fault_diag.lr = frame[5];
    fault_diag.pc = frame[6];
    fault_diag.xpsr = frame[7];
    fault_diag.valid_fields |= 1U; /* readable frame, not proof that its contents are uncorrupted */
  }
  RTC->BKP1R = kind;
  RTC->BKP2R = fault_diag.fault_tick;
  RTC->BKP3R = exc_return;
  RTC->BKP4R = fault_sp;
  RTC->BKP5R = fault_diag.pc;
  RTC->BKP6R = fault_diag.lr;
  RTC->BKP7R = fault_diag.xpsr;
  RTC->BKP8R = fault_diag.cfsr;
  RTC->BKP9R = fault_diag.hfsr;
  RTC->BKP10R = fault_diag.mmfar;
  RTC->BKP11R = fault_diag.bfar;
  RTC->BKP12R = original_msp;
  RTC->BKP13R = fault_diag.psp;
  RTC->BKP14R = fault_diag.basepri;
  RTC->BKP15R = primask;
  RTC->BKP16R = fault_diag.valid_fields;
  RTC->BKP17R = fault_diag.fault_msp_min_free;
  RTC->BKP19R = fault_diag.guard_at_fault;
  RTC->BKP18R = FaultBackupChecksum();
  RTC->BKP21R = task_id;
  RTC->BKP22R = (uint32_t)task_handle;
  RTC->BKP23R = fault_diag.fault_tick;
  RTC->BKP24R = fault_diag.psp;
  RTC->BKP25R = original_msp;
  RTC->BKP26R = fault_diag.basepri;
  RTC->BKP27R = primask;
  RTC->BKP28R = min_free;
  RTC->BKP29R = StackBackupChecksum();
  __DSB();
  RTC->BKP20R = (kind == STACK_FAULT_TASK) ? STACK_BACKUP_MAGIC : STACK_CONTEXT_MAGIC;
  RTC->BKP0R = FAULT_BACKUP_MAGIC;
  __DSB();
  NVIC_SystemReset();
  for (;;) { __NOP(); }
}

void StackDiag_RecordOverflow(TaskHandle_t task_handle) {
  overflow_task_override = task_handle;
  StackDiag_RecordCpuFault(STACK_FAULT_TASK, 0U, __get_PSP(), __get_MSP());
}

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);
void StartTask04(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  StackDiag_InitMspGuard(); /* arm only after startup calls have returned */
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* One static mutex for ALL I2C3 callers, created before any task runs. */
  if (XL9555_I2C_InitMutex() != HAL_OK) {
    HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
    Error_Handler();
  }
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of StateMachine */
  StateMachineHandle = osThreadNew(StartTask02, NULL, &StateMachine_attributes);

  /* creation of UART_RX */
  UART_RXHandle = osThreadNew(StartTask03, NULL, &UART_RX_attributes);

  /* creation of SafetyMonitor */
  SafetyMonitorHandle = osThreadNew(StartTask04, NULL, &SafetyMonitor_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  stack_task_handles[0] = (TaskHandle_t)defaultTaskHandle;
  stack_task_handles[1] = (TaskHandle_t)StateMachineHandle;
  stack_task_handles[2] = (TaskHandle_t)UART_RXHandle;
  stack_task_handles[3] = (TaskHandle_t)SafetyMonitorHandle;
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* 传送带电机已在 main.c 中初始化（四代机 TIM4_CH1 on PD12, XL9555 P003 方向） */

  /* Infinite loop */
  for(;;)
  {
    HAL_IWDG_Refresh(&hiwdg1);  /* 喂看门狗 */
    /* Keep the 5-second feed interval; sample stack watermarks once a second. */
    for (uint8_t sample = 0U; sample < 5U; sample++) {
      StackDiag_Sample();
#if UART_RING_DIAG_ENABLE
      uart_ring_diag_sample();
#endif
      osDelay(1000);
    }
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the StateMachine thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  uint32_t direction_check_tick = 0U;
  /* 状态机主循环（10ms周期） */
  for(;;)
  {
    /* Prepare an explicit reset before checking an old latched direction fault. */
    uint32_t now;
    XL9555_Process();
    SortingStateMachine_ProcessPhysicalButtons(&g_state_machine[0]);
    SortingStateMachine_ProcessResetAll();
    /* Detect changes AFTER successful direction writes, including conveyor drift. */
    now = osKernelGetTickCount();
    if ((now - direction_check_tick) >= 50U) {
      direction_check_tick = now;
      if (XL9555_Output_Check() != HAL_OK) {
        SortingStateMachine_ForceDirectionFault();
      }
    }
    /* 四代机双臂：两个实例都在同一个 10ms 任务里顺序推进；
     * 脉冲由 TIM 中断驱动，物理上两臂同时动作，状态机轮询交错。
     * 命令链（StartTask03）一帧投给两个实例，由 ProcessCommand 按地址过滤；
     * 急停/暂停为整机级命令，两实例都执行；视觉样品帧在 AddSample 内
     * 按换算后的机台 X 分派到对应实例。 */
    /* 物理按键（启动/暂停/复位）为整机级：只检测一次，函数内部广播到两臂，
     * 点启动两臂一起启动、点复位两臂一起复位。 */
    for (uint8_t arm = 0U; arm < ARM_COUNT; arm++) {
      SortingStateMachine_Run(&g_state_machine[arm]);
    }
    osDelay(10);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the UART_RX thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
  uint8_t byte;
  static UartReceiver_t uart_receiver1;

  /* 初始化USART2协议接收器（上位机通讯） */
  Production_UART_Init(&uart_receiver1);

#if ENABLE_MODBUS_SENSOR
  /* 初始化 Modbus 测距传感器模块（UART3） */
  Modbus_Sensor_Init();
#endif

  for(;;)
  {
    /* USART2: 上位机协议接收 */
#if UART_RING_DIAG_ENABLE
    uart_ring_diag_task_progress();
#endif
    while (uart_ring_getchar(&huart2, &byte) > 0) {
      if (Production_UART_ReceiveByte(&uart_receiver1, byte)) {
        /* Controller heartbeat must bypass per-arm dispatch to produce one reply. */
        if (uart_receiver1.frame.cmd == CMD_HEARTBEAT_ALL) {
          SortingStateMachine_SendHeartbeatAll(g_state_machine, &uart_receiver1.frame);
          continue;
        }
        /* 四代机双臂：一帧投给两个实例，由 ProcessCommand 内部按设备地址过滤
         * （0x01→臂1、0x02→臂2、0x00=广播→两臂都处理）。
         * 视觉样品帧在 ProcessCommand 内已限制为单一入口，不会重复入队。 */
        for (uint8_t arm = 0U; arm < ARM_COUNT; arm++) {
          SortingStateMachine_ProcessCommand(&g_state_machine[arm],
                                             &uart_receiver1.frame);
        }
      }
    }

    /* UART3 本地 Shell 调试命令 */
    uart_app_task();

    /* Separate raw direction telemetry: no UART calls from I2C/motor control paths. */
    Production_UART_ServiceDirectionTrace(&huart2);

    osDelay(5);
  }
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/**
* @brief Function implementing the SafetyMonitor thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask04 */
void StartTask04(void *argument)
{
  /* USER CODE BEGIN StartTask04 */
  /* 安全监控任务：等待 EXTI 中断事件，处理参考光电触发 */
  for(;;)
  {
    SafetyMonitor_TaskBody();
  }
  /* USER CODE END StartTask04 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

