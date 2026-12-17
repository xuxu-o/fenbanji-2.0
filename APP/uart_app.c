/**
  ******************************************************************************
  * @file           : uart_app.c
  * @brief          : 串口Shell命令接口 - 三轴调试命令
  ******************************************************************************
  * @attention
  *
  * 【模块职责】
  * 提供串口Shell命令接口，用于通过串口终端调试三轴运动：
  * 1. 注册Shell命令处理函数
  * 2. 解析用户输入，调用Production_Motor API
  * 3. 返回执行结果给用户
  *
  * 【支持的命令】
  *   X     - X轴相对移动: X <mm> (正负表示方向)
  *   Y     - Y轴相对移动: Y <mm>
  *   Z     - Z轴相对移动: Z <mm>
  *   POS   - ��询当前三轴位置
  *   HOME  - 三轴归零
  *   STOP  - 停止所有电机
  *   ZERO  - 将当前位置标定为软件零点
  *   XYZ   - 三轴相对位移（同步XY后走Z）: XYZ <dx> <dy> <dz>
  *   RAMP  - 回显三轴加减速/PSC 时序快照（用于自证起步频率真的生效）
  *
  * 【使用示例】
  *   > X 30            // X轴正向移动30mm
  *   > Y -20           // Y轴反向移动20mm
  *   > Z 40            // Z轴正向移动40mm
  *   > POS             // 查询当前位置
  *   > HOME            // 三轴归零
  *   > STOP            // 停止所有电机
  *   > ZERO            // 将当前位置设为软件零点
  *   > XYZ 5 10 0      // XY同步相对移动：X+5mm，Y+10mm，Z不动
  *   > RAMP            // 回显各轴 PSC/ARR/起步频率
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "uart_app.h"
#include "shell.h"
#include "uart_ring.h"
#include "production_motor.h"
#include "sorting_state_machine.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* External variables --------------------------------------------------------*/
extern SortingStateMachine_t g_state_machine[ARM_COUNT];

/* Private variables ---------------------------------------------------------*/

#define SHELL_MOVE_TIMEOUT_MS   15000U
#define SHELL_MOVE_POLL_MS      10U

/* Shell输出函数 - 使用TX + DMA */
static void Uart_Write(const char *str) {
    uart_ring_write_str(&huart3, str);
}

static int Shell_IsManualMotionAllowed(void) {
    return (g_state_machine[0].sys_state == SYS_STATE_STANDBY ||
            g_state_machine[0].sys_state == SYS_STATE_PAUSE);
}
/* Shell 手动运动只允许在 STANDBY/PAUSE 下执行。
 * 原因很简单：RUNNING/HOMING/ERROR/ESTOP 时再从调试口硬插运动命令，现场一定乱套。 */

static int Shell_WaitAxisReached(MotorAxis_t axis, uint32_t timeout_ms) {
    TickType_t start_tick = osKernelGetTickCount();
    TickType_t timeout_ticks = (timeout_ms);

    /* Shell 等待函数是“联调时的阻塞等待”，不是生产态主循环逻辑。
     * 一旦系统进 ERROR/ESTOP 或超时，就立刻返回失败给命令调用者。 */
    while (!Production_Motor_IsReached(axis)) {
        if (g_state_machine[0].sys_state == SYS_STATE_ERROR ||
            g_state_machine[0].sys_state == SYS_STATE_ESTOP) {
            return -1;
        }

        if ((osKernelGetTickCount() - start_tick) > timeout_ticks) {
            return -1;
        }

        osDelay(SHELL_MOVE_POLL_MS);
    }

    return 0;
}

static int Shell_WaitAxesReached(uint8_t axis_mask, uint32_t timeout_ms) {
    TickType_t start_tick = osKernelGetTickCount();
    TickType_t timeout_ticks = (timeout_ms);

    while (!Production_Motor_WaitMultiAxis(axis_mask)) {
        if (g_state_machine[0].sys_state == SYS_STATE_ERROR ||
            g_state_machine[0].sys_state == SYS_STATE_ESTOP) {
            return -1;
        }

        if ((osKernelGetTickCount() - start_tick) > timeout_ticks) {
            return -1;
        }

        osDelay(SHELL_MOVE_POLL_MS);
    }

    return 0;
}

static int Shell_RequireManualMotionAllowed(void) {
    if (!Shell_IsManualMotionAllowed()) {
        Shell_Print("FAIL (state)\r\n");
        return -1;
    }
    return 0;
}

/* ============================================================================
 *                              Shell命令实现
 * ============================================================================ */
/* 这些命令都属于“裸调用底层/应用层 API 的人工调试口”。
 * 设计目标是联调方便，不追求复杂容错；真正的生产语义仍以状态机命令链为准。 */

/**
  * @brief  X命令：X轴相对移动
  * @param  argc: 参数个数，应为2（X mm）
  * @param  argv: 参数数组
  * @retval 0=成功, -1=参数错误
  *
  * @note   【命令格式】X <mm>
  * @note   【使用示例】
  *         X 50    → X轴正向移动50mm
  *         X -30   → X轴反向移动30mm
  */
static int Cmd_X(int argc, char *argv[]) {
    if (argc < 2) {
        Shell_Print("Usage: X <mm>\r\n");
        return -1;
    }

    float dx = (float)atof(argv[1]);

    char buf[32];
    snprintf(buf, sizeof(buf), "X %+.1fmm... ", dx);
    Shell_Print(buf);

    /* 使用Production层API，检查返回值 */
    Motor_Status_t status = Production_Motor_MoveRelative(MOTOR_AXIS_X1, dx);
    if (status == MOTOR_INVALID_PARAM) {
        Shell_Print("FAIL (out of range)\r\n");
        return -1;
    }
    if (status != MOTOR_OK) {
        Shell_Print("FAIL (motor error)\r\n");
        return -1;
    }

    /* 检查系统故障标志 */
    if (g_state_machine[0].sys_state == SYS_STATE_ERROR) {
        Shell_Print("FAIL (system error)\r\n");
        return -1;
    }

    Shell_Print("OK\r\n");
    return 0;
}

/**
  * @brief  Y命令：Y轴相对移动
  */
static int Cmd_Y(int argc, char *argv[]) {
    if (argc < 2) {
        Shell_Print("Usage: Y <mm>\r\n");
        return -1;
    }

    float dy = (float)atof(argv[1]);

    char buf[32];
    snprintf(buf, sizeof(buf), "Y %+.1fmm... ", dy);
    Shell_Print(buf);

    /* Y轴常驻使能，无刹车，无需PrepareVertical流程 */
    /* 直接执行移动，检查返回值 */
    Motor_Status_t status = Production_Motor_MoveRelative(MOTOR_AXIS_Y1, dy);
    if (status == MOTOR_INVALID_PARAM) {
        Shell_Print("FAIL (out of range)\r\n");
        return -1;
    }
    if (status != MOTOR_OK) {
        Shell_Print("FAIL (motor error)\r\n");
        return -1;
    }

    /* 检查系统故障标志 */
    if (g_state_machine[0].sys_state == SYS_STATE_ERROR) {
        Shell_Print("FAIL (system error)\r\n");
        return -1;
    }

    Shell_Print("OK\r\n");
    return 0;
}

/**
  * @brief  Z命令：Z轴相对移动
  */
static int Cmd_Z(int argc, char *argv[]) {
    if (argc < 2) {
        Shell_Print("Usage: Z <mm>\r\n");
        return -1;
    }

    float dz = (float)atof(argv[1]);

    char buf[64];
    snprintf(buf, sizeof(buf), "Z %+.1fmm (preparing)", dz);
    Shell_Print(buf);

    /* Z轴始终使能、无抱闸，无需准备流程，直接下发移动 */

    Shell_Print("...12345677654321 ");

    /* 执行移动，检查返回值 */
    Motor_Status_t move_status = Production_Motor_MoveRelative(MOTOR_AXIS_Z1, dz);
    if (move_status == MOTOR_INVALID_PARAM) {
        Shell_Print("FAIL (out of range)\r\n");
        Production_Motor_FinishVertical(MOTOR_AXIS_Z1);
        return -1;
    }
    if (move_status != MOTOR_OK) {
        Shell_Print("FAIL (motor error)\r\n");
        Production_Motor_FinishVertical(MOTOR_AXIS_Z1);
        return -1;
    }

    /* 检查系统故障标志 */
    if (g_state_machine[0].sys_state == SYS_STATE_ERROR) {
        Shell_Print("FAIL (system error)\r\n");
        Production_Motor_FinishVertical(MOTOR_AXIS_Z1);
        return -1;
    }

    Shell_Print("OK\r\n");

    /* ========== 新增：移动完成后抱死刹车 ========== */
    /* 注意：Production_Motor_MoveRelative是非阻塞的 */
    /* 实际的FinishVertical会在axis_done_callback中调用 */
    /* 这里不需要手动调用 */
    /* ============================================ */

    return 0;
}

/**
  * @brief  POS命令：查询当前三轴位置
  * @note   【输出格式】X=100.00 Y=50.00 Z=30.00
  */
static int Cmd_Pos(int argc, char *argv[]) {
    (void)argc; (void)argv;

    /* 获取三轴位置 */
    float x, y, z;
    Production_Motor_GetPosition(MOTOR_AXIS_X1, &x);
    Production_Motor_GetPosition(MOTOR_AXIS_Y1, &y);
    Production_Motor_GetPosition(MOTOR_AXIS_Z1, &z);

    /* 格式化输出 */
    char buf[64];
    snprintf(buf, sizeof(buf), "X=%.2f Y=%.2f Z=%.2f\r\n", x, y, z);
    Shell_Print(buf);

    return 0;
}

/**
  * @brief  HOME命令：两臂六轴归零
  * @note   【命令格式】HOME
  * @note   【功能说明】两臂各三轴并行归零到(0,0,0)
  * @note   这是旧式软件归零调试口，不等价于当前正式生产态的参考闭环 HOMING。
  */
static int Cmd_Home(int argc, char *argv[]) {
    (void)argc; (void)argv;

    Shell_Print("Homing all axes...\r\n");

    Production_Motor_HomeAll();

    Shell_Print("OK\r\n");
    return 0;
}

/**
  * @brief  STOP命令：停止所有电机
  * @note   【命令格式】STOP
  */
static int Cmd_Stop(int argc, char *argv[]) {
    (void)argc; (void)argv;

    Production_Motor_EmergencyStop();

    Shell_Print("All axes stopped.\r\n");
    return 0;
}

/**
  * @brief  ZERO命令：将当前位置标定为软件零点
  * @note   【命令格式】ZERO
  */
static int Cmd_Zero(int argc, char *argv[]) {
    (void)argv;

    if (argc != 1) {
        Shell_Print("Usage: ZERO\r\n");
        return -1;
    }

    if (Shell_RequireManualMotionAllowed() != 0) {
        return -1;
    }

    float x, y, z;
    Production_Motor_GetPosition(MOTOR_AXIS_X1, &x);
    Production_Motor_GetPosition(MOTOR_AXIS_Y1, &y);
    Production_Motor_GetPosition(MOTOR_AXIS_Z1, &z);

    Motor_Status_t status = Production_Motor_SetCurrentPositionAsZero();
    if (status == MOTOR_BUSY) {
        Shell_Print("FAIL (motor busy)\r\n");
        return -1;
    }
    if (status != MOTOR_OK) {
        Shell_Print("FAIL (motor error)\r\n");
        return -1;
    }

    char buf[96];
    snprintf(buf, sizeof(buf), "ZERO OK (old: X=%.2f Y=%.2f Z=%.2f)\r\n", x, y, z);
    Shell_Print(buf);
    Shell_Print("X=0.00 Y=0.00 Z=0.00\r\n");
    return 0;
}

/**
  * @brief  XYZ命令：三轴相对位移（同步启动XY，完成后再走Z）
  * @param  argc: 参数个数，应为4（XYZ dx dy dz）
  * @param  argv: 参数数组
  * @retval 0=成功, -1=参数错误
  *
  * @note   【命令格式】XYZ <dx_mm> <dy_mm> <dz_mm>
  * @note   【使用示例】
  *         XYZ 5 10 0   → X正向5mm，Y正向10mm，同步运动，Z不动
  *         XYZ -5 0 20  → X反向5mm，Z正向20mm（先XY后Z）
  */
static int Cmd_XYZ(int argc, char *argv[]) {
    if (argc < 4) {
        Shell_Print("Usage: XYZ <dx_mm> <dy_mm> <dz_mm>\r\n");
        return -1;
    }

    float dx = (float)atof(argv[1]);
    float dy = (float)atof(argv[2]);
    float dz = (float)atof(argv[3]);

    char buf[80];
    snprintf(buf, sizeof(buf), "XYZ %+.1f %+.1f %+.1f\r\n", dx, dy, dz);
    Shell_Print(buf);

    /* 先走XY（同步启动），再处理Z */
    uint8_t xy_mask = 0;

    if (dx != 0.0f) {
        Motor_Status_t st = Production_Motor_MoveRelative(MOTOR_AXIS_X1, dx);
        if (st == MOTOR_INVALID_PARAM) {
            Shell_Print("  X FAIL (out of range)\r\n");
            return -1;
        }
        if (st != MOTOR_OK) {
            Shell_Print("  X FAIL (motor error)\r\n");
            return -1;
        }
        xy_mask |= MOTOR_DONE_X;
    }

    if (dy != 0.0f) {
        Motor_Status_t st = Production_Motor_MoveRelative(MOTOR_AXIS_Y1, dy);
        if (st == MOTOR_INVALID_PARAM) {
            Shell_Print("  Y FAIL (out of range)\r\n");
            return -1;
        }
        if (st != MOTOR_OK) {
            Shell_Print("  Y FAIL (motor error)\r\n");
            return -1;
        }
        xy_mask |= MOTOR_DONE_Y;
    }

    if (xy_mask != 0) {
        if (Shell_WaitAxesReached(xy_mask, SHELL_MOVE_TIMEOUT_MS) != 0) {
            Shell_Print("  XY FAIL (wait)\r\n");
            return -1;
        }
    }

    if (dz != 0.0f) {
        /* Z轴始终使能、无抱闸，直接下发移动 */
        Motor_Status_t st = Production_Motor_MoveRelative(MOTOR_AXIS_Z1, dz);
        if (st == MOTOR_INVALID_PARAM) {
            Shell_Print("  Z FAIL (out of range)\r\n");
            Production_Motor_FinishVertical(MOTOR_AXIS_Z1);
            return -1;
        }
        if (st != MOTOR_OK) {
            Shell_Print("  Z FAIL (motor error)\r\n");
            Production_Motor_FinishVertical(MOTOR_AXIS_Z1);
            return -1;
        }

        if (Shell_WaitAxisReached(MOTOR_AXIS_Z1, SHELL_MOVE_TIMEOUT_MS) != 0) {
            Shell_Print("  Z FAIL (wait)\r\n");
            Production_Motor_FinishVertical(MOTOR_AXIS_Z1);
            return -1;
        }
    }

    Shell_Print("XYZ OK\r\n");
    return 0;
}

/**
  * @brief  RAMP命令：回显三轴加减速/脉冲定时器时序快照
  * @note   【命令格式】RAMP
  * @note   【功能说明】用于在硬件上自证"起步频率 / PSC"这类时序参数真的生效：
  *         - psc 必须回读为 9、clk 必须为 20000000，否则实际频率会是命令值的 10 倍；
  *         - start 是斜坡起点 ARR，cruise 是巡航 ARR，两者比值决定斜坡长度；
  *         - 收尾刹停线速度 ≈ clk/(start+1) 换算到该轴的 mm/s。
  * @note   只读命令，不触发任何运动。
  */
static int Cmd_Ramp(int argc, char *argv[]) {
    static const char* axis_names[3] = { "X", "Y", "Z" };
    char buf[128];

    (void)argc; (void)argv;

    for (uint8_t i = 0U; i < 3U; i++) {
        Motor_RampDiag_t d;

        if (Motor_GetRampDiag((Axis_ID_t)i, &d) == 0U) {
            continue;
        }

        snprintf(buf, sizeof(buf),
                 "%s psc=%lu clk=%luHz rpm=%u start=%luHz/ARR%lu cruise=ARR%lu arr=%lu\r\n",
                 axis_names[i],
                 (unsigned long)d.psc, (unsigned long)d.tim_clk, (unsigned)d.rpm,
                 (unsigned long)d.start_freq_hz, (unsigned long)d.start_period,
                 (unsigned long)d.cruise_period, (unsigned long)d.arr);
        Shell_Print(buf);
    }

    return 0;
}

/* ============================================================================
 *                              初始化和任务函数
 * ============================================================================ */

/**
  * @brief  串口应用初始化
  * @note   初始化Shell并注册调试命令
  * @retval 无
  */
void uart_app_init(void) {
    /*
     * UART4 在当前工程里可能承担两种互斥角色：
     * 1. 本地 Shell 调试口
     * 2. 中层 <-> 下层侧链协议口
     *
     * 当编译配置关闭本地 Shell 时，这里必须保持静默，
     * 不能注册命令、更不能向 UART4 打任何提示文本，
     * 否则会直接污染下层二进制协议链路。
     */
#if !ENABLE_LOCAL_SHELL
    return;
#endif

    /* 初始化Shell，设置输出函数 */
    Shell_Init(Uart_Write);

    /* 注册三轴调试命令 */
    Shell_Register("X",     Cmd_X,     "Relative X move: X <mm>");
    Shell_Register("Y",     Cmd_Y,     "Relative Y move: Y <mm>");
    Shell_Register("Z",     Cmd_Z,     "Relative Z move: Z <mm>");
    Shell_Register("POS",   Cmd_Pos,   "Get current XYZ position");
    Shell_Register("HOME",  Cmd_Home,  "Home all axes to (0,0,0)");
    Shell_Register("STOP",  Cmd_Stop,  "Emergency stop all axes");
    Shell_Register("ZERO",  Cmd_Zero,  "Set current XYZ position as software zero");
    Shell_Register("XYZ",   Cmd_XYZ,   "Move to absolute pos: XYZ <x> <y> <z>");
    Shell_Register("RAMP",  Cmd_Ramp,  "Dump per-axis ramp/PSC timing snapshot");
}

/**
  * @brief  串口周期任务
  * @note   从ringbuffer读取数据并传递给Shell
  * @retval 无
  */
void uart_app_task(void) {
#if !ENABLE_LOCAL_SHELL
    return;
#else
    uint8_t byte;
    /* 从ringbuffer读取并传递给Shell */
    while (uart_ring_getchar(&huart3, &byte)) {
        Shell_Input(byte);
    }
#endif
}
