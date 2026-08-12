/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "dma.h"
#include "i2c.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "mydefine.h"
#include "sorting_state_machine.h"
#include "uart_app.h"
#include "production_uart.h"
#include "uart_ring.h"
#include "rival_protocol.h"
#include "zone_manager.h"
#include "modbus_sensor.h"
#include "XL9555.h"
#include "xl9555_output.h"
#include "dynamic_zone_planner.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define Y_LIMIT2_DEBOUNCE_MS   5U   /* Y轴普通限位 P03 触发去抖（与 Z 参考一致） */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* freertos.c 中定义的 SafetyMonitor 任务句柄 */
extern osThreadId_t SafetyMonitorHandle;

/* 全局分拣状态机实例 */
SortingStateMachine_t g_state_machine;
static osThreadId_t g_task_safety_monitor_handle = NULL;

/* DMA接收缓冲区定义在 uart_ring.c 中，此处不再重复定义 */

/* 安全事件快照 */
typedef enum {
    SAFETY_EVENT_XY_REF_X = (1UL << 0),
    SAFETY_EVENT_XY_REF_Y = (1UL << 1),
    SAFETY_EVENT_Z_REF_UPPER = (1UL << 2),
    SAFETY_EVENT_Z_REF_LOWER = (1UL << 3),
    SAFETY_EVENT_Y_LIMIT2   = (1UL << 4),
    SAFETY_EVENT_X_LEFT     = (1UL << 5)
} SafetyMonitorEventBits_t;

typedef enum {
    SAFETY_EVENT_SLOT_XY_REF_X = 0,
    SAFETY_EVENT_SLOT_XY_REF_Y,
    SAFETY_EVENT_SLOT_Z_REF_UPPER,
    SAFETY_EVENT_SLOT_Z_REF_LOWER,
    SAFETY_EVENT_SLOT_Y_LIMIT2,
    SAFETY_EVENT_SLOT_X_LEFT,
    SAFETY_EVENT_SLOT_COUNT
} SafetyMonitorEventSlot_t;

typedef struct {
    uint32_t tick;
    uint8_t level_high;
    uint8_t xy_in_slow_window;
    uint32_t trigger_pulses;
} SafetyMonitorEventSnapshot_t;

static volatile SafetyMonitorEventSnapshot_t g_safety_event_snapshots[SAFETY_EVENT_SLOT_COUNT];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

static uint32_t SafetyMonitor_PinToEventBit(uint16_t gpio_pin);
static int8_t SafetyMonitor_PinToEventSlot(uint16_t gpio_pin);
static GPIO_PinState SafetyMonitor_ReadPinState(uint16_t gpio_pin);
static void SafetyMonitor_HandleXYReferenceEvent(MotorAxis_t axis,
                                                 SafetyMonitorEventSlot_t slot,
                                                 uint16_t gpio_pin);
static void SafetyMonitor_HandleZReferenceEvent(SafetyMonitorEventSlot_t slot,
                                                uint16_t gpio_pin);
static void SafetyMonitor_HandleYLimit2Event(SafetyMonitorEventSlot_t slot,
                                             uint16_t gpio_pin);
static void SafetyMonitor_HandleXLeftLimitEvent(SafetyMonitorEventSlot_t slot,
                                                uint16_t gpio_pin);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ==================== USART2 发送硬件通路冒烟测试 ==================== */
#define TEST_USART2_SEND_AA   0   /* 1=启用：main 中循环 DMA 发送 0xAA；0=关闭（正常程序） */

#if TEST_USART2_SEND_AA
/**
  * @brief  USART2 发送通路冒烟测试（走源程序的 DMA 发送路径，永不返回）
  * @details 调用与源程序相同的发送原语 uart_ring_write()，数据经
  *          uart_ring_kick_tx → HAL_UART_Transmit_DMA 发出，
  *          持续发送 0xAA（串口工具 HEX 模式应收连续 AA；
  *          示波器在 PA2 和 RS485 A/B 线上应看到方波）。
  * @note   本函数在传送带发脉冲之后、RTOS 启动之前调用，
  *         调用后系统不再启动。测试完毕请把宏改为 0 重新烧录。
  */
static void Test_USART2_SendAA_Loop(void)
{
    uint8_t tx_buf[32];
    uint16_t i;

    for (i = 0U; i < (uint16_t)sizeof(tx_buf); i++)   /* 填充 0xAA 测试数据 */
    {
        tx_buf[i] = 0xAAU;
    }

    uart_ring_init();   /* 提前初始化环形缓冲与 DMA（替代 main 后面的初始化） */

    for (;;)
    {
        (void)uart_ring_write(&huart2, tx_buf, (rt_uint16_t)sizeof(tx_buf));  /* 源程序同款 DMA 发送 */
        HAL_IWDG_Refresh(&hiwdg1);   /* 喂狗，防止 IWDG 复位打断测试 */
        HAL_Delay(10);
    }
}
#endif /* TEST_USART2_SEND_AA */

/* ==================== 生产流程模拟冒烟测试 ==================== */
#define TEST_MOTOR_PULSE   0   /* 1=启用：上电回零后自动跑区域1/区域2生产流程模拟；0=关闭（正常程序） */

#if TEST_MOTOR_PULSE
/**
  * @brief  生产流程下位机模拟冒烟测试（绕过状态机与通信，流程跑完进死循环）
  * @details 上电后顺序执行：
  *          0. 复位回零（与正式回零同口径：Z 上行找 P05、X 负向找 P00、Y 正向找 P02，
  *             触发即停并锚定 0，再走 X+600/Y-600 中心偏移到停靠点，离开传感器）
  *          1. 停靠点稳定 3 秒
  *          2. 区域1：移到起点(-500,-270) → 测距→下降→放置→回升
  *             → 取珍珠棉(移到棉区)→测距→下降→吸棉→提棉回升
  *             → 盖珍珠棉(移回起点→下降→放棉)→再下压压紧→回升
  *          3. 回停靠点（零点）
  *          4. 区域2：移到起点(350,550) → 与区域1完全相同的流程
  *          5. 回停靠点，进死循环喂狗
  *
  *          Z 轴方向约定（与 motor.c 一致）：正=CW=下降，负=CCW=上升。
  *          限位/参考传感器全部走 XL9555（低电平触发）；测试在 RTOS 启动前运行，
  *          缓存刷新链路（50ms 轮询任务 / PC8 INT 中断）均不可用，
  *          故回零改为实时 I2C 读取，并禁用 PC8 所在 EXTI9_5 中断避免并发撞 I2C。
  *          测距下降口径与生产一致：
  *            放置下降 = 测距 - 60(传感器安装偏移) - 100(安全余量)，下限 2mm
  *            取棉下降 = 测距 - 60，下限 2mm
  *            盖棉下降 = 复用放置下降距离（同生产 COVER 复用 PLACE）
  * @note   调用点在 SortingStateMachine_Init 之前，此时 I2C3/TIM1/TIM4/TIM8/XL9555 均已就绪；
  *         本函数不返回、不进 RTOS。测试完毕把宏改回 0 重新烧录，
  *         本块全部代码随预处理消失，不留任何残留。
  *         上电前请确认各轴留有机械余量。
  */

/* 测试参数（数值口径均与生产对应宏一致，见注释） */
#define TEST_HOME_SPEED_X_RPM   80U      /* 与生产 CORNER_HOME_SPEED_RPM 一致 */
#define TEST_HOME_SPEED_Y_RPM   160U     /* 生产 CORNER_HOME_SPEED_RPM*2 */
#define TEST_HOME_TIMEOUT_MS    40000U   /* 回零传感器等待超时（Y全程约15s，留足余量） */
#define TEST_Z_HOME_TRAVEL_MM   120.0f   /* Z 上找窗口，覆盖最大下探深度（下参考约46mm） */
#define TEST_XY_HOME_TRAVEL_MM  2000.0f  /* XY 找参考行程帽（=软件限位帽，触发即停） */
#define TEST_CENTER_OFFSET_MM   600.0f   /* 与生产 CORNER_HOME_OFFSET_X/Y_MM 一致 */
#define TEST_FOAM_PRESS_MM      5.0f     /* 盖棉后额外下压压紧量 */
#define TEST_VACUUM_DELAY_MS    300U     /* 与 VACUUM_SUCTION/RELEASE_DELAY_MS 一致 */
#define TEST_SETTLE_MS          500U     /* XY到位稳定等待，与 MOVE_SETTLE_DELAY_MS 一致 */

/* 真空继电器（PF9）：低电平=吸附，高电平=关闭（与状态机 VacuumOn/Off 一致） */
#define TEST_VACUUM_ON()   HAL_GPIO_WritePin(VACUUM_RELAY_GPIO_Port, VACUUM_RELAY_Pin, GPIO_PIN_RESET)
#define TEST_VACUUM_OFF()  HAL_GPIO_WritePin(VACUUM_RELAY_GPIO_Port, VACUUM_RELAY_Pin, GPIO_PIN_SET)

/* 回零后的零点停靠点坐标（区域间统一先回这里再出发） */
static float test_home_x = 0.0f;
static float test_home_y = 0.0f;

/* 把被 FreeRTOS 临界区误屏蔽的中断放回来（BASEPRI 清 0）。
   调度器启动前 uxCriticalNesting 是垃圾值 0xaaaaaaaa（port.c 要到调度器启动才清 0），
   生产运动栈里第一个 taskENTER_CRITICAL 会把 BASEPRI 拉到 0x50 且 taskEXIT_CRITICAL
   永远解不开，优先级 5 的 TIM1/4/8 脉冲计数中断会被永久屏蔽（电机只会一直转）。
   本测试所有等待循环持续调用本函数，把中断及时放回。 */
static void test_unmask_irqs(void)
{
    __set_BASEPRI(0U);
}

/* 喂狗延时：IWDG 超时约 32s，长延时必须分段喂狗 */
static void test_delay_ms(uint32_t ms)
{
    uint32_t start = HAL_GetTick();
    while ((HAL_GetTick() - start) < ms) {
        test_unmask_irqs();
        HAL_IWDG_Refresh(&hiwdg1);
    }
}

/* 等待轴到位（运动下发失败时底层会补 done 标志，本循环不会死等） */
static void test_wait_axis(MotorAxis_t axis)
{
    while (!Production_Motor_IsReached(axis)) {
        test_unmask_irqs();
        HAL_IWDG_Refresh(&hiwdg1);
    }
}

/* 辅助函数：读取测距传感器（阻塞式，轮询 HAL 自包含实现）。
   注意：不能走源程序的 uart_ring 链路——其端口表 s_ports[] 只注册了 USART2，
   USART3 的 Modbus 收发会被 find_port==NULL 静默丢弃，读数永远超时。
   收发口径对齐参考工程（PCB SPLITTER2.0）：HAL_UART_Transmit 轮询直发；
   接收用轮询 HAL_UART_Receive（不依赖全局 RxCpltCallback，保持测试块自包含）。
   读前 500ms 稳定等待（同 MODBUS_SENSOR_STABLE_DELAY_MS），
   响应超时 500ms（同 MODBUS_SENSOR_TIMEOUT_MS）；失败返回 0，由调用方钳到最小下降 2mm。 */
static uint16_t test_read_sensor(void)
{
    uint8_t req[MODBUS_REQUEST_LEN];
    uint8_t resp[MODBUS_RESPONSE_LEN];
    uint16_t crc;

    test_delay_ms(500);  /* 传感器稳定等待 */

    /* 清场：中止可能的残留接收状态 + 清溢出标志 + 排空接收寄存器噪声字节 */
    (void)HAL_UART_AbortReceive(&huart3);
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    while (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_RXNE) != RESET) {
        (void)huart3.Instance->RDR;
    }

    /* 请求帧：01 03 00 01 00 01 [CRC_L] [CRC_H] */
    req[0] = MODBUS_SENSOR_ADDR;
    req[1] = MODBUS_FUNC_READ_HOLDING;
    req[2] = (uint8_t)(MODBUS_SENSOR_REG_START >> 8);
    req[3] = (uint8_t)(MODBUS_SENSOR_REG_START & 0xFFU);
    req[4] = (uint8_t)(MODBUS_SENSOR_REG_COUNT >> 8);
    req[5] = (uint8_t)(MODBUS_SENSOR_REG_COUNT & 0xFFU);
    crc = Modbus_CRC16(req, 6U);
    req[6] = (uint8_t)(crc & 0xFFU);
    req[7] = (uint8_t)(crc >> 8);

    if (HAL_UART_Transmit(&huart3, req, MODBUS_REQUEST_LEN, 100U) != HAL_OK) {
        return 0U;
    }
    if (HAL_UART_Receive(&huart3, resp, MODBUS_RESPONSE_LEN, MODBUS_SENSOR_TIMEOUT_MS) != HAL_OK) {
        return 0U;
    }

    /* 帧头/功能码/字节数 + CRC 校验（与参考工程回调、Modbus_Sensor_Poll 同一口径） */
    if (resp[0] != MODBUS_SENSOR_ADDR ||
        resp[1] != MODBUS_FUNC_READ_HOLDING ||
        resp[2] != 0x02U) {
        return 0U;
    }
    crc = Modbus_CRC16(resp, 5U);
    if (crc != ((uint16_t)resp[5] | ((uint16_t)resp[6] << 8))) {
        return 0U;
    }

    return (uint16_t)(((uint16_t)resp[3] << 8) | resp[4]);
}

/* 实时读取 XL9555 参考/限位传感器电平（绕过缓存直读 I2C）。
   @retval 1=触发（低电平命中），0=未触发，0xFF=I2C 读失败（供调用方兜底计数） */
static uint8_t test_ref_active(uint16_t xl9555_bit)
{
    uint16_t value;
    if (XL9555_Read_Input(&value) != HAL_OK) {
        return 0xFFU;
    }
    XL9555_UpdateInputCache(value);   /* 顺手同步缓存，保持与生产口径一致 */
    return (value & xl9555_bit) == 0U ? 1U : 0U;
}

/* 单轴回零：朝参考传感器方向运动，触发即停并锚定 0（同生产角落回零口径） */
static void test_home_axis(MotorAxis_t axis, float travel_mm, uint16_t xl9555_bit)
{
    uint8_t i2c_fail_count = 0U;

    /* 上电已压在参考点上：直接锚定，不再顶传感器 */
    if (test_ref_active(xl9555_bit) == 1U) {
        Production_Motor_SetPosition(axis, 0.0f);
        return;
    }
    (void)Production_Motor_MoveRelative(axis, travel_mm);
    uint32_t start = HAL_GetTick();
    while ((HAL_GetTick() - start) < TEST_HOME_TIMEOUT_MS) {
        test_unmask_irqs();
        HAL_IWDG_Refresh(&hiwdg1);
        uint8_t active = test_ref_active(xl9555_bit);
        if (active == 0xFFU) {
            /* I2C 连续读失败 = 传感器链路已瞎：立即停轴并锁死测试，禁止盲跑撞机 */
            if (++i2c_fail_count >= 100U) {
                Production_Motor_StopAxis(axis);
                for (;;) {
                    HAL_IWDG_Refresh(&hiwdg1);
                }
            }
            continue;
        }
        i2c_fail_count = 0U;
        if (active == 1U) {
            Production_Motor_StopAxis(axis);
            break;
        }
    }
    test_wait_axis(axis);
    Production_Motor_SetPosition(axis, 0.0f);   /* 触发点锚定为 0 */
}

/* XY 移到指定坐标（差值法，同生产 State_Move），到位后等稳定 */
static void test_move_xy_to(float target_x, float target_y)
{
    float cur_x, cur_y;
    Production_Motor_GetPosition(MOTOR_AXIS_X, &cur_x);
    Production_Motor_GetPosition(MOTOR_AXIS_Y, &cur_y);
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_X, target_x - cur_x);
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_Y, target_y - cur_y);
    test_wait_axis(MOTOR_AXIS_X);
    test_wait_axis(MOTOR_AXIS_Y);
    test_delay_ms(TEST_SETTLE_MS);
}

/* 单个区域的完整生产工艺模拟：测距→下降→放置→回升→取棉→测距→下降→盖棉→下压→回升 */
static void test_zone_flow(float zone_x, float zone_y)
{
    float place_descent;
    float foam_descent;
    uint16_t distance;

    /* 移到区域起点 */
    test_move_xy_to(zone_x, zone_y);

    /* 测距 → 下降（口径同生产 PLACE：测距-60-100，下限2mm；正=下降） */
    distance = test_read_sensor();
    place_descent = (float)distance - 60.0f - 100.0f;
    if (place_descent < 2.0f) place_descent = 2.0f;
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_Z, place_descent);
    test_wait_axis(MOTOR_AXIS_Z);

    /* 放置：关真空释放 */
    TEST_VACUUM_OFF();
    test_delay_ms(TEST_VACUUM_DELAY_MS);

    /* 回升（负=上升） */
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_Z, -place_descent);
    test_wait_axis(MOTOR_AXIS_Z);

    /* 取珍珠棉：移到棉区 */
    test_move_xy_to(FOAM_ZONE_X, FOAM_ZONE_Y);

    /* 测距 → 下降到棉面（口径同生产 GETFOAM：测距-60，下限2mm） */
    distance = test_read_sensor();
    foam_descent = (float)distance - 60.0f;
    if (foam_descent < 2.0f) foam_descent = 2.0f;
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_Z, foam_descent);
    test_wait_axis(MOTOR_AXIS_Z);

    /* 吸棉 → 提棉回升 */
    TEST_VACUUM_ON();
    test_delay_ms(TEST_VACUUM_DELAY_MS);
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_Z, -foam_descent);
    test_wait_axis(MOTOR_AXIS_Z);

    /* 盖珍珠棉：移回区域起点，复用放置下降距离（同生产 COVER），放棉 */
    test_move_xy_to(zone_x, zone_y);
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_Z, place_descent);
    test_wait_axis(MOTOR_AXIS_Z);
    TEST_VACUUM_OFF();
    test_delay_ms(TEST_VACUUM_DELAY_MS);

    /* 再下压压紧珍珠棉 → 回升到安全位 */
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_Z, TEST_FOAM_PRESS_MM);
    test_wait_axis(MOTOR_AXIS_Z);
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_Z, -(place_descent + TEST_FOAM_PRESS_MM));
    test_wait_axis(MOTOR_AXIS_Z);
}

static void Test_MotorPulse_Loop(void)
{
    /* RTOS 启动前先解一次中断屏蔽：FreeRTOS 临界区嵌套计数此时是垃圾值，
       后续生产栈调用会反复把 BASEPRI 屏蔽上，各等待循环里会持续清（test_unmask_irqs） */
    __set_BASEPRI(0U);

    /* 初始化电机驱动和测距传感器（正常流程在 SortingStateMachine_Init 中调用，这里提前） */
    Production_Motor_Init();
    Modbus_Sensor_Init();

    /* 确保真空关闭 */
    TEST_VACUUM_OFF();

    /* 测试期禁用 PC8(XL9555 INT) 所在的 EXTI9_5 中断：
       ISR 内会做阻塞式 I2C 读，与本测试主循环的实时 I2C 轮询并发会撞坏 I2C 句柄状态。
       本测试不进 RTOS、永不返回，无需恢复（PB5 物理脚中断同属此组，测试内无消费者）。 */
    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);

    /* ===== 上电复位（回零），与正式回零链同口径 ===== */
    /* Z 先行：负方向=上升，找上限位 P05，先把垂直轴抬到安全高度。
       位置窗口上界为 0（上参考点），直接发负向行程会被窗口拒绝，
       故先把账本预置为行程窗口值，让上行目标正好落在 0 */
    Production_Motor_SetPosition(MOTOR_AXIS_Z, TEST_Z_HOME_TRAVEL_MM);
    test_home_axis(MOTOR_AXIS_Z, -TEST_Z_HOME_TRAVEL_MM, XL9555_BIT_Z_UPPER);

    /* XY 角落回零：先降速（贴生产 CORNER_HOME_SPEED_RPM），避免高速冲过光电 */
    Axis_SetSpeed_RPM(AXIS_X, TEST_HOME_SPEED_X_RPM);
    Axis_SetSpeed_RPM(AXIS_Y, TEST_HOME_SPEED_Y_RPM);
    test_home_axis(MOTOR_AXIS_X, -TEST_XY_HOME_TRAVEL_MM, XL9555_BIT_X_RIGHT);  /* X 负方向找 P00 */
    test_home_axis(MOTOR_AXIS_Y,  TEST_XY_HOME_TRAVEL_MM, XL9555_BIT_Y_REF);    /* Y 正方向找 P02 */

    /* 恢复生产默认速度（与 Production_Motor_Init 同一换算口径）：
       X = 333mm/s*30*60/3200 ≈ 187RPM；Y = 666*61*60/3200 ≈ 762RPM，钳到 MOTOR_MAX_RPM_Y=400 */
    Axis_SetSpeed_RPM(AXIS_X, 187U);
    Axis_SetSpeed_RPM(AXIS_Y, 400U);

    /* 与生产一致：触发点锚定 0 后走中心偏移，离开传感器到停靠点 */
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_X,  TEST_CENTER_OFFSET_MM);
    (void)Production_Motor_MoveRelative(MOTOR_AXIS_Y, -TEST_CENTER_OFFSET_MM);
    test_wait_axis(MOTOR_AXIS_X);
    test_wait_axis(MOTOR_AXIS_Y);

    /* 停靠点（机械中心）即二代机实际零点：偏移到位后把账本重新锚定为 (0,0)，
       区域1/区域2/棉区坐标常量均以此零点为原点，直接当绝对坐标使用 */
    Production_Motor_SetPosition(MOTOR_AXIS_X, 0.0f);
    Production_Motor_SetPosition(MOTOR_AXIS_Y, 0.0f);

    /* 记录零点停靠点：区域间统一先回这里再出发 */
    Production_Motor_GetPosition(MOTOR_AXIS_X, &test_home_x);
    Production_Motor_GetPosition(MOTOR_AXIS_Y, &test_home_y);

    /* 稳定 3 秒后进入生产流程模拟 */
    test_delay_ms(3000U);

    /* ===== 第一步：区域1（起点 -500,-270） ===== */
    test_zone_flow(DYNAMIC_ZONE_UPPER_START_X, DYNAMIC_ZONE_UPPER_START_Y);

    /* 区域1执行完，先回零点再执行区域2 */
    test_move_xy_to(test_home_x, test_home_y);

    /* ===== 第二步：区域2（起点 350,550），流程与区域1相同 ===== */
    test_zone_flow(DYNAMIC_ZONE_LOWER_START_X, DYNAMIC_ZONE_LOWER_START_Y);

    /* 全部完成，回零点 */
    test_move_xy_to(test_home_x, test_home_y);

    /* 测试完成，进入死循环喂狗 */
    for (;;) {
        __set_BASEPRI(0U);
        HAL_IWDG_Refresh(&hiwdg1);
        HAL_Delay(100);
    }
}

#undef TEST_VACUUM_ON
#undef TEST_VACUUM_OFF
#endif /* TEST_MOTOR_PULSE */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM12_Init();
  MX_IWDG1_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_I2C3_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  /* 延时确保 I2C 稳定后再初始化状态机 */
				XL9555_Output_Init(0x0000U);
				HAL_Delay(100);
				XL9555_Output_WritePin(0, 0, GPIO_PIN_RESET);

			/* 输入芯片（0x20）上电初始化：配置全端口为输入，并读入真实初始电平播种缓存。
			 * 缺失时 last_valid 停在上电初值 0xFFFF，XL9555_ReadPin 恒返“未触发”，
			 * 回零/限位全部失效（回零第1段轮询不到传感器会超时锁定 ERROR_POSITION_INVALID） */
			(void)XL9555_Init();
	      __HAL_TIM_SET_PRESCALER(&htim3, 22);
	      __HAL_TIM_SET_AUTORELOAD(&htim3, 65535);
	      HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
      __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_4, 32767);
#if TEST_USART2_SEND_AA
      /* USART2 发送通路冒烟测试：循环 DMA 发送 0xAA，永不返回（不进 RTOS） */
      Test_USART2_SendAA_Loop();
#endif
#if TEST_MOTOR_PULSE
      /* 生产流程模拟冒烟测试：上电回零 → 区域1/区域2 工艺模拟，跑完进死循环（不进 RTOS） */
      Test_MotorPulse_Loop();
#endif
  /* 初始化分拣状态机 */
  SortingStateMachine_Init(&g_state_machine, &huart2);

  /* 初始化 UART DMA 环形缓冲 */
  uart_ring_init();

  /* 初始化 Shell 调试入口 */
  uart_app_init();

  /* 清除复位标志 */
  __HAL_RCC_CLEAR_RESET_FLAGS();

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* ========== SafetyMonitor 辅助函数 ========== */
static uint32_t SafetyMonitor_PinToEventBit(uint16_t gpio_pin) {
    switch (gpio_pin) {
        case XY_REF_X_Pin:    return SAFETY_EVENT_XY_REF_X;
        case XY_REF_Y_Pin:    return SAFETY_EVENT_XY_REF_Y;
        case Z_REF_UPPER_Pin: return SAFETY_EVENT_Z_REF_UPPER;
        case Z_REF_LOWER_Pin: return SAFETY_EVENT_Z_REF_LOWER;
        case Y_LIMIT2_Pin:    return SAFETY_EVENT_Y_LIMIT2;
        case X_LEFT_Pin:      return SAFETY_EVENT_X_LEFT;
        default:              return 0UL;
    }
}

static int8_t SafetyMonitor_PinToEventSlot(uint16_t gpio_pin) {
    switch (gpio_pin) {
        case XY_REF_X_Pin:    return SAFETY_EVENT_SLOT_XY_REF_X;
        case XY_REF_Y_Pin:    return SAFETY_EVENT_SLOT_XY_REF_Y;
        case Z_REF_UPPER_Pin: return SAFETY_EVENT_SLOT_Z_REF_UPPER;
        case Z_REF_LOWER_Pin: return SAFETY_EVENT_SLOT_Z_REF_LOWER;
        case Y_LIMIT2_Pin:    return SAFETY_EVENT_SLOT_Y_LIMIT2;
        case X_LEFT_Pin:      return SAFETY_EVENT_SLOT_X_LEFT;
        default:              return -1;
    }
}

static GPIO_PinState SafetyMonitor_ReadPinState(uint16_t gpio_pin) {
    uint8_t active;
    switch (gpio_pin) {
        case XY_REF_X_Pin:    active = XL9555_ReadPin(XL9555_BIT_X_RIGHT);   break;  /* P00 */
        case XY_REF_Y_Pin:    active = XL9555_ReadPin(XL9555_BIT_Y_REF);     break;  /* P02 */
        case Z_REF_UPPER_Pin: active = XL9555_ReadPin(XL9555_BIT_Z_UPPER);   break;  /* P05 */
        case Z_REF_LOWER_Pin: active = XL9555_ReadPin(XL9555_BIT_Z_LOWER);   break;  /* P01 */
        case Y_LIMIT2_Pin:    active = XL9555_ReadPin(XL9555_BIT_Y_LIMIT2);  break;  /* P03 */
        case X_LEFT_Pin:      active = XL9555_ReadPin(XL9555_BIT_X_LEFT);    break;  /* P07 */
        default:              return GPIO_PIN_RESET;
    }
    /* XL9555_ReadPin 返回 1=激活（低电平），转换为 GPIO_PIN_RESET */
    return active ? GPIO_PIN_RESET : GPIO_PIN_SET;
}

void SafetyMonitor_OnGpioExti(uint16_t gpio_pin) {
    uint32_t event_bit = SafetyMonitor_PinToEventBit(gpio_pin);
    int8_t slot = SafetyMonitor_PinToEventSlot(gpio_pin);
    GPIO_PinState pin_state;

    if ((event_bit == 0UL) || (slot < 0) || (g_task_safety_monitor_handle == NULL)) {
        return;
    }

    pin_state = SafetyMonitor_ReadPinState(gpio_pin);
    if (pin_state != GPIO_PIN_RESET) {
        return;
    }

    g_safety_event_snapshots[slot].tick = osKernelGetTickCount();
    g_safety_event_snapshots[slot].level_high = 1U;
    g_safety_event_snapshots[slot].xy_in_slow_window = 0U;
    g_safety_event_snapshots[slot].trigger_pulses = 0U;

    if (gpio_pin == XY_REF_X_Pin) {
        g_safety_event_snapshots[slot].xy_in_slow_window =
            Production_Motor_IsXYReferenceInSlowWindow(MOTOR_AXIS_X);
        g_safety_event_snapshots[slot].trigger_pulses = Axis_GetCurrentPulses(AXIS_X);
    } else if (gpio_pin == XY_REF_Y_Pin) {
        g_safety_event_snapshots[slot].xy_in_slow_window =
            Production_Motor_IsXYReferenceInSlowWindow(MOTOR_AXIS_Y);
        g_safety_event_snapshots[slot].trigger_pulses = Axis_GetCurrentPulses(AXIS_Y);
    } else if (gpio_pin == Z_REF_UPPER_Pin || gpio_pin == Z_REF_LOWER_Pin) {
        g_safety_event_snapshots[slot].trigger_pulses = Axis_GetCurrentPulses(AXIS_Z);
    } else if (gpio_pin == Y_LIMIT2_Pin) {
        g_safety_event_snapshots[slot].trigger_pulses = Axis_GetCurrentPulses(AXIS_Y);
    } else if (gpio_pin == X_LEFT_Pin) {
        g_safety_event_snapshots[slot].trigger_pulses = Axis_GetCurrentPulses(AXIS_X);
    }

    osThreadFlagsSet(g_task_safety_monitor_handle, event_bit);
}

static void SafetyMonitor_HandleXYReferenceEvent(MotorAxis_t axis,
                                                 SafetyMonitorEventSlot_t slot,
                                                 uint16_t gpio_pin) {
    /* 角落回零模式下，传感器触发由状态机轮询处理，EXTI 事件直接跳过 */
    if (g_state_machine.xy_ref_mode == XY_REF_MODE_CORNER_HOME) {
        return;
    }

    uint32_t now_tick;
    uint32_t event_tick;
    uint8_t event_in_slow_window;
    uint32_t trigger_pulses;
    uint8_t axis_state;
    Motor_Status_t commit_status;

    axis_state = (axis == MOTOR_AXIS_X) ?
                 g_state_machine.xy_ref_x_state :
                 g_state_machine.xy_ref_y_state;

    if (!Production_Motor_IsXYReferenceActive(axis)) {
        /* 非参考搜索状态下触发 = 硬限位事件（XY使能联动安全机制）：
           去抖复读仍压住 → 急停 + XY失能锁存 + 锁存故障报警，直到上位机复位才解除。
           （旧口径仅记录诊断；现按限位保护需求升级为失能+报警） */
        event_tick = g_safety_event_snapshots[slot].tick;
        now_tick = osKernelGetTickCount();
        if ((now_tick - event_tick) < Y_LIMIT2_DEBOUNCE_MS) {
            osDelay(Y_LIMIT2_DEBOUNCE_MS - (now_tick - event_tick));
        }
        if (SafetyMonitor_ReadPinState(gpio_pin) != GPIO_PIN_RESET) {
            return;   /* 毛刺，忽略 */
        }
        if (axis_state != XY_REF_AXIS_SOFT_HOME) {
            SortingStateMachine_RecordXYReferenceDiag(&g_state_machine,
                                                     axis,
                                                     XY_REF_DIAG_UNEXPECTED_TRIGGER);
        }
        Production_Motor_LatchXYLimitFault();
        SortingStateMachine_ForceFault(&g_state_machine, ERROR_POSITION_INVALID);
        return;
    }

    event_in_slow_window = g_safety_event_snapshots[slot].xy_in_slow_window;
    if (!event_in_slow_window ||
        !Production_Motor_IsXYReferenceInSlowWindow(axis)) {
        if (g_state_machine.xy_ref_active &&
            axis_state != XY_REF_AXIS_SOFT_HOME &&
            axis_state != XY_REF_AXIS_DONE &&
            axis_state != XY_REF_AXIS_ABORTED &&
            axis_state != XY_REF_AXIS_FAULT) {
            SortingStateMachine_RecordXYReferenceDiag(&g_state_machine,
                                                     axis,
                                                     XY_REF_DIAG_UNEXPECTED_TRIGGER);
            SortingStateMachine_ForceFault(&g_state_machine, ERROR_POSITION_INVALID);
        }
        return;
    }

    event_tick = g_safety_event_snapshots[slot].tick;
    now_tick = osKernelGetTickCount();
    if ((now_tick - event_tick) < XY_REF_DEBOUNCE_MS) {
        osDelay(XY_REF_DEBOUNCE_MS - (now_tick - event_tick));
    }

    if (SafetyMonitor_ReadPinState(gpio_pin) != GPIO_PIN_SET) {
        SortingStateMachine_RecordXYReferenceDiag(&g_state_machine,
                                                 axis,
                                                 XY_REF_DIAG_DEBOUNCE_REJECTED);
        return;
    }

    if (!Production_Motor_IsXYReferenceActive(axis) ||
        !Production_Motor_IsXYReferenceInSlowWindow(axis)) {
        axis_state = (axis == MOTOR_AXIS_X) ?
                     g_state_machine.xy_ref_x_state :
                     g_state_machine.xy_ref_y_state;
        if (g_state_machine.xy_ref_active &&
            axis_state != XY_REF_AXIS_SOFT_HOME &&
            axis_state != XY_REF_AXIS_DONE &&
            axis_state != XY_REF_AXIS_ABORTED &&
            axis_state != XY_REF_AXIS_FAULT) {
            SortingStateMachine_RecordXYReferenceDiag(&g_state_machine,
                                                     axis,
                                                     XY_REF_DIAG_UNEXPECTED_TRIGGER);
            SortingStateMachine_ForceFault(&g_state_machine, ERROR_POSITION_INVALID);
        }
        return;
    }

    if (SafetyMonitor_ReadPinState(XY_REF_X_Pin) == GPIO_PIN_RESET &&
        SafetyMonitor_ReadPinState(XY_REF_Y_Pin) == GPIO_PIN_RESET) {
        uint8_t x_legal =
            SortingStateMachine_IsXYReferenceLevelLegal(&g_state_machine, MOTOR_AXIS_X);
        uint8_t y_legal =
            SortingStateMachine_IsXYReferenceLevelLegal(&g_state_machine, MOTOR_AXIS_Y);

        if (!x_legal || !y_legal) {
            SortingStateMachine_RecordXYReferenceDiag(&g_state_machine,
                                                     MOTOR_AXIS_MAX,
                                                     XY_REF_DIAG_BOTH_ACTIVE);
            SortingStateMachine_ForceFault(&g_state_machine, ERROR_POSITION_INVALID);
            return;
        }
    }

    trigger_pulses = g_safety_event_snapshots[slot].trigger_pulses;
    commit_status = Production_Motor_CommitXYReferenceHit(axis,
                                                          0.0f,
                                                          trigger_pulses,
                                                          event_tick);
    if (commit_status != MOTOR_OK) {
        SortingStateMachine_RecordXYReferenceDiag(&g_state_machine,
                                                 axis,
                                                 XY_REF_DIAG_COMMIT_FAILED);
        SortingStateMachine_ForceFault(&g_state_machine, ERROR_POSITION_INVALID);
    }
}

static void SafetyMonitor_HandleZReferenceEvent(SafetyMonitorEventSlot_t slot,
                                                uint16_t gpio_pin) {
    uint32_t now_tick;
    uint32_t event_tick;
    uint32_t trigger_pulses;
    ZReferenceEventResult_t result;

    event_tick = g_safety_event_snapshots[slot].tick;
    now_tick = osKernelGetTickCount();
    if ((now_tick - event_tick) < Z_REF_DEBOUNCE_MS) {
        osDelay(Z_REF_DEBOUNCE_MS - (now_tick - event_tick));
    }

    if (SafetyMonitor_ReadPinState(gpio_pin) != GPIO_PIN_RESET) {
        return;
    }

    if (Production_Motor_ShouldIgnoreZReferenceEvent(gpio_pin)) {
        return;
    }

    if (!Production_Motor_IsZReferenceActive()) {
        /* 非参考搜索期间：Z 上下限位触发均不报警、不失能。
           P05 是停靠位（Z=0）合法触发；P01 失能保护按需求移除。 */
        if (g_state_machine.vertical_adjust_pending) {
            SortingStateMachine_HandleVerticalAdjustReferenceHit(&g_state_machine, gpio_pin);
        }
        return;
    }

    /* 仅参考搜索期间校验：双传感器同时有效 = 传感器/接线故障 */
    if (SafetyMonitor_ReadPinState(Z_REF_UPPER_Pin) == GPIO_PIN_RESET &&
        SafetyMonitor_ReadPinState(Z_REF_LOWER_Pin) == GPIO_PIN_RESET) {
        Production_Motor_SetZReferenceFaultReason(Z_REF_FAULT_BOTH_ACTIVE);
        SortingStateMachine_ForceFault(&g_state_machine, ERROR_POSITION_INVALID);
        return;
    }

    trigger_pulses = Axis_GetCurrentPulses(AXIS_Z);
    result = Production_Motor_HandleZReferenceEvent(gpio_pin,
                                                    trigger_pulses,
                                                    event_tick);
    if (result == Z_REF_EVENT_FAULT) {
        SortingStateMachine_ForceFault(&g_state_machine, ERROR_POSITION_INVALID);
    }
}

/**
  * @brief  Y轴普通限位 P03 事件处理（纯安全限位，不参与回零，回零参考仍为 P02）
  * @note   对齐 Z 下限位语义：去抖确认后任何时刻触发均无条件锁存故障，
  *         不做回零豁免——回零向 P02 方向运动，碰到 P03 即属异常，必须兜底
  */
static void SafetyMonitor_HandleYLimit2Event(SafetyMonitorEventSlot_t slot,
                                             uint16_t gpio_pin) {
    uint32_t now_tick;
    uint32_t event_tick;

    event_tick = g_safety_event_snapshots[slot].tick;
    now_tick = osKernelGetTickCount();
    if ((now_tick - event_tick) < Y_LIMIT2_DEBOUNCE_MS) {
        osDelay(Y_LIMIT2_DEBOUNCE_MS - (now_tick - event_tick));
    }

    /* 去抖后复读电平：已释放说明是毛刺，忽略 */
    if (SafetyMonitor_ReadPinState(gpio_pin) != GPIO_PIN_RESET) {
        return;
    }

    Production_Motor_LatchXYLimitFault();
    SortingStateMachine_ForceFault(&g_state_machine, ERROR_POSITION_INVALID);
}

/**
  * @brief  X轴左限位 P07 事件处理（纯安全限位，不参与回零，回零参考仍为 P00）
  * @note   与 Y_LIMIT2 同一语义：去抖确认后急停 + XY失能锁存 + 锁存故障报警，
  *         解除唯一入口是上位机复位
  */
static void SafetyMonitor_HandleXLeftLimitEvent(SafetyMonitorEventSlot_t slot,
                                                uint16_t gpio_pin) {
    uint32_t now_tick;
    uint32_t event_tick;

    event_tick = g_safety_event_snapshots[slot].tick;
    now_tick = osKernelGetTickCount();
    if ((now_tick - event_tick) < Y_LIMIT2_DEBOUNCE_MS) {
        osDelay(Y_LIMIT2_DEBOUNCE_MS - (now_tick - event_tick));
    }

    /* 去抖后复读电平：已释放说明是毛刺，忽略 */
    if (SafetyMonitor_ReadPinState(gpio_pin) != GPIO_PIN_RESET) {
        return;
    }

    Production_Motor_LatchXYLimitFault();
    SortingStateMachine_ForceFault(&g_state_machine, ERROR_POSITION_INVALID);
}

/**
  * @brief  安全监控任务主体（由 freertos.c 中的 StartTask04 调用）
  * @note   等待 XL9555 INT 中断事件（PC8），分发到对应的处理函数
  */
void SafetyMonitor_TaskBody(void) {
    uint32_t event_bits = 0UL;

    /* 任务首次运行时缓存自身句柄（main 中无法提前缓存：那时任务尚未创建，句柄为 NULL） */
    if (g_task_safety_monitor_handle == NULL) {
        g_task_safety_monitor_handle = osThreadGetId();
    }

    /* 等待线程标志（来自 XL9555 INT 中断的 osThreadFlagsSet）。
       掩码只允许 bit0~bit30：传 0xFFFFFFFF 会被 CMSIS-RTOS2 判为非法参数立即返回，
       导致本任务（最高优先级）空转并饿死全部低优先级任务 */
    uint32_t flags = osThreadFlagsWait(
        (uint32_t)(SAFETY_EVENT_XY_REF_X | SAFETY_EVENT_XY_REF_Y |
                   SAFETY_EVENT_Z_REF_UPPER | SAFETY_EVENT_Z_REF_LOWER |
                   SAFETY_EVENT_Y_LIMIT2 | SAFETY_EVENT_X_LEFT),
        osFlagsWaitAny, osWaitForever);

    if (flags & 0x80000000U) {
        /* 出错或超时，忽略 */
        return;
    }

    event_bits = flags;

    if ((event_bits & SAFETY_EVENT_XY_REF_X) != 0UL) {
        SafetyMonitor_HandleXYReferenceEvent(MOTOR_AXIS_X,
                                             SAFETY_EVENT_SLOT_XY_REF_X,
                                             XY_REF_X_Pin);
    }
    if ((event_bits & SAFETY_EVENT_XY_REF_Y) != 0UL) {
        SafetyMonitor_HandleXYReferenceEvent(MOTOR_AXIS_Y,
                                             SAFETY_EVENT_SLOT_XY_REF_Y,
                                             XY_REF_Y_Pin);
    }
    if ((event_bits & SAFETY_EVENT_Z_REF_UPPER) != 0UL) {
        SafetyMonitor_HandleZReferenceEvent(SAFETY_EVENT_SLOT_Z_REF_UPPER,
                                           Z_REF_UPPER_Pin);
    }
    if ((event_bits & SAFETY_EVENT_Z_REF_LOWER) != 0UL) {
        SafetyMonitor_HandleZReferenceEvent(SAFETY_EVENT_SLOT_Z_REF_LOWER,
                                           Z_REF_LOWER_Pin);
    }
    if ((event_bits & SAFETY_EVENT_Y_LIMIT2) != 0UL) {
        SafetyMonitor_HandleYLimit2Event(SAFETY_EVENT_SLOT_Y_LIMIT2,
                                         Y_LIMIT2_Pin);
    }
    if ((event_bits & SAFETY_EVENT_X_LEFT) != 0UL) {
        SafetyMonitor_HandleXLeftLimitEvent(SAFETY_EVENT_SLOT_X_LEFT,
                                            X_LEFT_Pin);
    }
}

void vApplicationStackOverflowHook(osThreadId_t task_id, const char *task_name)
{
  (void)task_id;
  (void)task_name;
  for(;;);
}

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  if (htim->Instance == TIM4) {
    Motor_TIM4_Callback();  /* X轴 */
  } else if (htim->Instance == TIM8) {
    Motor_TIM8_Callback();   /* Y轴 */
  } else if (htim->Instance == TIM1) {
    Motor_TIM1_Callback();   /* Z轴 */
  }
  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
