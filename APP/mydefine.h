#ifndef __MYDEFINE_H__
#define __MYDEFINE_H__

/* ========== HAL 库头文件 ========== */
#include "main.h"
#include "gpio.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "motor.h"

/* ========== C 标准头文件 ========== */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

/* ========== 应用层头文件 ========== */
#include "uart_app.h"
#include "shell.h"
#include "modbus_sensor.h"

/* ========== UART4 角色模式开关 ========== */
/*
 * 当前项目的硬件现实：
 * - 上层 <-> 中层 业务协议仍固定走 USART1
 * - 中层板载 USART6 已损坏，无法继续承担中层 <-> 下层侧链协议
 * - 现场确认 UART4 只会在“本地调试”或“下层链路”两种场景中二选一使用，
 *   不会同时接两个主机抢占同一收发口
 *
 * 因此这里采用“编译期互斥角色”收口 UART4：
 * 1. RIVAL_LINK_OVER_UART4
 *    - 联调/运行模式
 *    - UART4 作为中层 <-> 下层的协议链路口
 *    - 中层本地 Shell 完全禁用，避免 Shell 文本污染下层二进制协议流
 *
 * 2. LOCAL_SHELL_OVER_UART4
 *    - 维护模式
 *    - UART4 只做中层本地 Shell 调试
 *    - 中层 <-> 下层侧链功能整体关闭，不再尝试占用 UART4
 *
 * 注意：
 * - 两种模式严格互斥，不能同时启用
 * - 后续如果硬件修复，只需要在这里切换角色宏，并恢复侧链口映射即可
 */
/* [功能变更] 侧链协议已停用，UART4 改为 Modbus 测距传感器专用口
#define RIVAL_LINK_OVER_UART4
*/
//#define LOCAL_SHELL_OVER_UART4

/* [功能变更] 侧链/Shell 互斥检查已停用，UART4 现专供 Modbus 传感器
#if defined(RIVAL_LINK_OVER_UART4) && defined(LOCAL_SHELL_OVER_UART4)
#error "RIVAL_LINK_OVER_UART4 and LOCAL_SHELL_OVER_UART4 cannot be enabled simultaneously"
#endif

#if !defined(RIVAL_LINK_OVER_UART4) && !defined(LOCAL_SHELL_OVER_UART4)
#error "Exactly one UART4 role mode must be selected"
#endif
*/

/* [功能变更] 侧链协议已停用，强制关闭 */
#define ENABLE_RIVAL_LINK   0U
#define ENABLE_LOCAL_SHELL  0U
#define RIVAL_LINK_UART      ((UART_HandleTypeDef*)0)
#define RIVAL_LINK_UART_NAME "MODBUS_SENSOR"

/* ========== 测试模式开关 ========== */
/* Z轴电机独立测试模式（启用后替代状态机任务） */
//#define Z_AXIS_TEST_MODE

/* X轴电机独立测试模式（启用后替代状态机任务，执行固定次数往返运动） */
/* 说明：具体脉冲数/转速/循环次数在 Core/Src/main.c 的 X_AXIS_TEST_* 宏中配置 */
//#define X_AXIS_TEST_MODE

/* Y轴电机独立测试模式（启用后替代状态机任务，执行固定次数往返运动） */
/* 说明：具体脉冲数/转速/循环次数在 Core/Src/main.c 的 Y_AXIS_TEST_* 宏中配置 */
//#define Y_AXIS_TEST_MODE

/* Z轴空松闸测试模式（启用后替代状态机任务，仅拉高使能205ms后关闭） */
//#define Z_AXIS_BRAKE_RELEASE_TEST_MODE

/* XYZ流程测试模式（启用后替代状态机任务，按预设XY点位 + Z上下参考点模拟真实取放流程）
 * 说明：如需在流程结束后额外验证一轮状态机闭环，可在 Core/Src/main.c 中打开
 *       XYZ_FLOW_TEST_TAIL_VERIFY_MODE：
 *       - 0 = 关闭尾部验证
 *       - 1 = 仅验证正式HOME
 *       - 2 = 仅验证空闲1分钟后的自动维护校准
 *       默认关闭，避免把流程联调和尾部状态机联调混在一起。
 *       注意：这里只是测试入口开关说明，真正的验证前置条件和收尾口径见 main.c 对应实现注释。 */
//#define XYZ_FLOW_TEST_MODE

/* Z轴往返误差累计测试模式（启用后替代状态机任务，下参考点收口/上参考点收口循环50次） */
//#define Z_AXIS_REPEAT_ACCURACY_TEST_MODE
/* Z轴双参考输入监视模式（启用后替代状态机任务，循环打印PB4/PB5原始电平，方便手动点动联调） */
//#define Z_REF_INPUT_MONITOR_TEST_MODE

/* 真空继电器IO测试模式（沿用 VALVE_TEST_MODE 名称，启用后替代状态机任务，验证 PG14 开关链路） */
//#define VALVE_TEST_MODE

/* 电机GPIO测试模式（启用后替代状态机任务，周期性切换各电机DIR/EN电平） */
//#define MOTOR_GPIO_TEST_MODE

/* 编译期互斥检查：测试模式不能同时启用 */
/* 说明：所有“替代状态机”的测试任务都按单模式设计，避免多个高优先级测试任务同时抢占 */
#if defined(VALVE_TEST_MODE) && defined(Z_AXIS_TEST_MODE)
#error "VALVE_TEST_MODE and Z_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(VALVE_TEST_MODE) && defined(Z_AXIS_BRAKE_RELEASE_TEST_MODE)
#error "VALVE_TEST_MODE and Z_AXIS_BRAKE_RELEASE_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(VALVE_TEST_MODE) && defined(XYZ_FLOW_TEST_MODE)
#error "VALVE_TEST_MODE and XYZ_FLOW_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(VALVE_TEST_MODE) && defined(MOTOR_GPIO_TEST_MODE)
#error "VALVE_TEST_MODE and MOTOR_GPIO_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(VALVE_TEST_MODE) && defined(Z_AXIS_REPEAT_ACCURACY_TEST_MODE)
#error "VALVE_TEST_MODE and Z_AXIS_REPEAT_ACCURACY_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(VALVE_TEST_MODE) && defined(Z_REF_INPUT_MONITOR_TEST_MODE)
#error "VALVE_TEST_MODE and Z_REF_INPUT_MONITOR_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_TEST_MODE) && defined(MOTOR_GPIO_TEST_MODE)
#error "Z_AXIS_TEST_MODE and MOTOR_GPIO_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_TEST_MODE) && defined(X_AXIS_TEST_MODE)
#error "Z_AXIS_TEST_MODE and X_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_TEST_MODE) && defined(Y_AXIS_TEST_MODE)
#error "Z_AXIS_TEST_MODE and Y_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_TEST_MODE) && defined(Z_AXIS_REPEAT_ACCURACY_TEST_MODE)
#error "Z_AXIS_TEST_MODE and Z_AXIS_REPEAT_ACCURACY_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_TEST_MODE) && defined(Z_REF_INPUT_MONITOR_TEST_MODE)
#error "Z_AXIS_TEST_MODE and Z_RE_INPUT_MONITOR_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_TEST_MODE) && defined(Z_AXIS_BRAKE_RELEASE_TEST_MODE)
#error "Z_AXIS_TEST_MODE and Z_AXIS_BRAKE_RELEASE_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_TEST_MODE) && defined(XYZ_FLOW_TEST_MODE)
#error "Z_AXIS_TEST_MODE and XYZ_FLOW_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_BRAKE_RELEASE_TEST_MODE) && defined(MOTOR_GPIO_TEST_MODE)
#error "Z_AXIS_BRAKE_RELEASE_TEST_MODE and MOTOR_GPIO_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_BRAKE_RELEASE_TEST_MODE) && defined(X_AXIS_TEST_MODE)
#error "Z_AXIS_BRAKE_RELEASE_TEST_MODE and X_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_BRAKE_RELEASE_TEST_MODE) && defined(Y_AXIS_TEST_MODE)
#error "Z_AXIS_BRAKE_RELEASE_TEST_MODE and Y_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_BRAKE_RELEASE_TEST_MODE) && defined(XYZ_FLOW_TEST_MODE)
#error "Z_AXIS_BRAKE_RELEASE_TEST_MODE and XYZ_FLOW_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_BRAKE_RELEASE_TEST_MODE) && defined(Z_AXIS_REPEAT_ACCURACY_TEST_MODE)
#error "Z_AXIS_BRAKE_RELEASE_TEST_MODE and Z_AXIS_REPEAT_ACCURACY_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_BRAKE_RELEASE_TEST_MODE) && defined(Z_REF_INPUT_MONITOR_TEST_MODE)
#error "Z_AXIS_BRAKE_RELEASE_TEST_MODE and Z_REF_INPUT_MONITOR_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(XYZ_FLOW_TEST_MODE) && defined(MOTOR_GPIO_TEST_MODE)
#error "XYZ_FLOW_TEST_MODE and MOTOR_GPIO_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(XYZ_FLOW_TEST_MODE) && defined(X_AXIS_TEST_MODE)
#error "XYZ_FLOW_TEST_MODE and X_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(XYZ_FLOW_TEST_MODE) && defined(Y_AXIS_TEST_MODE)
#error "XYZ_FLOW_TEST_MODE and Y_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(XYZ_FLOW_TEST_MODE) && defined(Z_AXIS_REPEAT_ACCURACY_TEST_MODE)
#error "XYZ_FLOW_TEST_MODE and Z_AXIS_REPEAT_ACCURACY_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(XYZ_FLOW_TEST_MODE) && defined(Z_REF_INPUT_MONITOR_TEST_MODE)
#error "XYZ_FLOW_TEST_MODE and Z_REF_INPUT_MONITOR_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(MOTOR_GPIO_TEST_MODE) && defined(X_AXIS_TEST_MODE)
#error "MOTOR_GPIO_TEST_MODE and X_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(MOTOR_GPIO_TEST_MODE) && defined(Y_AXIS_TEST_MODE)
#error "MOTOR_GPIO_TEST_MODE and Y_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(MOTOR_GPIO_TEST_MODE) && defined(Z_AXIS_REPEAT_ACCURACY_TEST_MODE)
#error "MOTOR_GPIO_TEST_MODE and Z_AXIS_REPEAT_ACCURACY_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(MOTOR_GPIO_TEST_MODE) && defined(Z_REF_INPUT_MONITOR_TEST_MODE)
#error "MOTOR_GPIO_TEST_MODE and Z_REF_INPUT_MONITOR_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(X_AXIS_TEST_MODE) && defined(Y_AXIS_TEST_MODE)
#error "X_AXIS_TEST_MODE and Y_AXIS_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(X_AXIS_TEST_MODE) && defined(VALVE_TEST_MODE)
#error "X_AXIS_TEST_MODE and VALVE_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Y_AXIS_TEST_MODE) && defined(VALVE_TEST_MODE)
#error "Y_AXIS_TEST_MODE and VALVE_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(X_AXIS_TEST_MODE) && defined(Z_AXIS_REPEAT_ACCURACY_TEST_MODE)
#error "X_AXIS_TEST_MODE and Z_AXIS_REPEAT_ACCURACY_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(X_AXIS_TEST_MODE) && defined(Z_REF_INPUT_MONITOR_TEST_MODE)
#error "X_AXIS_TEST_MODE and Z_REF_INPUT_MONITOR_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Y_AXIS_TEST_MODE) && defined(Z_AXIS_REPEAT_ACCURACY_TEST_MODE)
#error "Y_AXIS_TEST_MODE and Z_AXIS_REPEAT_ACCURACY_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Y_AXIS_TEST_MODE) && defined(Z_REF_INPUT_MONITOR_TEST_MODE)
#error "Y_AXIS_TEST_MODE and Z_REF_INPUT_MONITOR_TEST_MODE cannot be enabled simultaneously"
#endif

#if defined(Z_AXIS_REPEAT_ACCURACY_TEST_MODE) && defined(Z_REF_INPUT_MONITOR_TEST_MODE)
#error "Z_AXIS_REPEAT_ACCURACY_TEST_MODE and Z_REF_INPUT_MONITOR_TEST_MODE cannot be enabled simultaneously"
#endif

/*
 * Z_REF_INPUT_MONITOR_TEST_MODE 需要通过 UART4 Shell 手动点动 Z 轴联调。
 * 如果当前把 UART4 编译成下层协议链路口，测试任务虽然能启动，
 * 但现场会出现“屏幕说明说可以手动调，实际一个字都敲不进去”的假象。
 * 这里直接做编译期收口，避免产生这种阴间组合。
 */
#if defined(Z_REF_INPUT_MONITOR_TEST_MODE) && !defined(LOCAL_SHELL_OVER_UART4)
#error "Z_REF_INPUT_MONITOR_TEST_MODE requires LOCAL_SHELL_OVER_UART4"
#endif

/* ========== 外部变量声明 ========== */
/* UART句柄 */
extern UART_HandleTypeDef huart2;           // 串口2句柄（上位机通讯）
extern UART_HandleTypeDef huart3;           // 串口3句柄（Modbus测距传感器）

/* DMA句柄 */
extern DMA_HandleTypeDef hdma_usart2_rx;    // 串口2 DMA接收句柄
extern DMA_HandleTypeDef hdma_usart2_tx;    // 串口2 DMA发送句柄

/* DMA接收缓冲区 */
extern uint8_t uart2_rx_dma_buffer[256];    // 串口2 DMA接收缓冲区（上位机通讯），256字节≥最大帧138字节
extern uint8_t uart_dma_buffer[128];        // 串口DMA处理缓冲区（预留）

/* 电机回调 */
extern void Motor_MotionCompleteCallback(void);

/* ========== Modbus 测距传感器配置 ========== */
/*
 * 功能变更说明（替代下位机方案）：
 *
 * 原 UART4 承担中层 <-> 下层侧链协议（rival_protocol），
 * 去掉下位机后，UART4 改为 Modbus RTU 测距传感器通信口。
 *
 * - 传感器常电工作，持续测距
 * - 主控运动到各区域时发起一次 Modbus 读取
 * - Z轴按传感器读数动态下压
 *
 * 启用此模式后，侧链协议（rival_protocol）相关代码不再生效。
 */
#define ENABLE_MODBUS_SENSOR    1U

/** @brief Modbus 传感器使用的 UART 口 */
#define MODBUS_SENSOR_UART      (&huart3)
#define MODBUS_SENSOR_UART_NAME "USART3"

#endif /* __MYDEFINE_H__ */
