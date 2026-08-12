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
extern SortingStateMachine_t g_state_machine;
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

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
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
  /* add threads, ... */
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
  /* 传送带电机已在 main.c 中初始化（TIM3_CH4 on PB1, XL9555 P00 方向） */

  /* Infinite loop */
  for(;;)
  {
    HAL_IWDG_Refresh(&hiwdg1);  /* 喂看门狗 */
    osDelay(5000);              /* 5秒喂一次，超时约32.7秒 */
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
  /* 状态机主循环（10ms周期） */
  for(;;)
  {
    /* 50ms 节流轮询 XL9555 输入，保持电平缓存新鲜
       （兜底 INT 丢失/上电竞态；正常边沿由 INT 中断实时同步） */
    XL9555_Process();
    SortingStateMachine_Run(&g_state_machine);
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
    while (uart_ring_getchar(&huart2, &byte) > 0) {
      if (Production_UART_ReceiveByte(&uart_receiver1, byte)) {
        /* 完整帧接收完成，处理命令 */
        SortingStateMachine_ProcessCommand(&g_state_machine,
                                          &uart_receiver1.frame);
      }
    }

    /* UART3 本地 Shell 调试命令 */
    uart_app_task();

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

