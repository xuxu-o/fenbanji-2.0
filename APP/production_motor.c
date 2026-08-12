/**
  ******************************************************************************
  * @file           : production_motor.c
  * @brief          : 分拣系统电机控制接口实现 - 三轴独立控制（精简版）
  *
  * @details        本模块是电机控制的应用层接口，负责：
  *                 1. 三轴电机（X/Y/Z）的相对位移控制和归零操作
  *                 2. 坐标管理：维护三轴的当前位置（mm）和目标位置
  *                 3. 完成状态检测：通过标志位通知状态机电机是否到位
  *                 4. 急停恢复：急停时冻结进度，恢复时从中断点继续移动
  *                 5. 软件限位保护：防止电机超出安全范围
  *
  * @note           精简版：移除了双路配置依赖，保留核心电机控制功能
  *                 状态机和故障处理逻辑待后续讨论后实现
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "production_motor.h"
#include "motor.h"
#include "XL9555.h"
#include "xl9555_output.h"
#include "shell.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>

/* Private function prototypes -----------------------------------------------*/
static void axis_done_callback_common(Axis_ID_t axis);
static uint16_t ProductionBaseRpm(MotorAxis_t axis);
static Motor_Status_t StartRelativeMoveInternal(MotorAxis_t axis,
                                                float distance_mm,
                                                uint8_t use_const_speed,
                                                uint16_t const_rpm);
static uint8_t IsXYReferenceAxis(MotorAxis_t axis);
static void ClearAxisResumeState(MotorAxis_t axis);
static void ResetZReferenceContext(void);
static void ArmZSpeedOverride(uint16_t rpm);
static void RecordZReferenceFault(ZReferenceFaultReason_t reason);
static uint8_t IsZUpperReferenceReleasedStable(void);
static uint8_t HasConflictingZReferenceLevel(void);

typedef enum {
    Z_REF_TARGET_NONE = 0,
    Z_REF_TARGET_UPPER,
    Z_REF_TARGET_LOWER
} ZRefTarget_t;

typedef enum {
    XY_REF_SEARCH_IDLE = 0,
    XY_REF_SEARCH_MOVE_TO_WINDOW,
    XY_REF_SEARCH_SLOW_WINDOW,
    XY_REF_SEARCH_EXTEND,
    XY_REF_SEARCH_DONE,
    XY_REF_SEARCH_ABORTED,
    XY_REF_SEARCH_FAULT
} XYRefSearchState_t;

typedef struct {
    uint8_t active;
    uint8_t committed;
    XYRefSearchState_t state;
    float window_start_mm;
    float expected_ref_mm;
    float extend_budget_mm;
    uint32_t trigger_pulses;
    TickType_t trigger_tick;
} XYRefSearchContext_t;
/* XY参考搜索上下文只描述“轴级搜索过程”，不负责最终业务判定：
 * 1. 主线程先把轴推到参考窗口前沿；
 * 2. 进入低速窗口后，真正的命中锁存由 EXTI -> Task_SafetyMonitor 提交；
 * 3. 如果窗口内没收口，再由状态机发起有限补找，避免无限找点。 */

typedef enum {
    Z_REF_SEARCH_IDLE = 0,
    Z_REF_SEARCH_LEAVING_UPPER,
    Z_REF_SEARCH_MAIN_MOVE,
    Z_REF_SEARCH_START_CORRECTION,
    Z_REF_SEARCH_CORRECTION,
    Z_REF_SEARCH_WAIT_TARGET_CONFIRM,
    Z_REF_SEARCH_DONE,
    Z_REF_SEARCH_ABORTED,
    Z_REF_SEARCH_FAULT
} ZRefSearchState_t;

typedef struct {
    uint8_t active;
    uint8_t committed;
    ZRefSearchState_t state;
    ZRefTarget_t target;
    float target_ref_mm;
    float correction_budget_mm;
    uint32_t release_window_pulses;
    TickType_t correction_start_tick;
    TickType_t post_reached_observe_start_tick;
    uint32_t trigger_pulses;
    TickType_t trigger_tick;
} ZRefSearchContext_t;
/* Z参考搜索上下文承接“主运动 + 有限补找 + 命中提交”这一整条闭环：
 * - active 表示当前仍处于参考收口链
 * - committed 表示已经由参考事件完成重锚定
 * - release_window_pulses 只用于“从上点离开”这一特殊判定，防止下行起步时把原地高电平误认成新命中 */

static void ZRefDebugLogStart(const char* action,
                              float current_z,
                              float target_mm,
                              float distance_mm,
                              float correction_budget_mm,
                              float release_window_mm,
                              uint32_t release_window_pulses);
static void ZRefDebugLogState(const char* tag);
static const char* ZRefTargetName(ZRefTarget_t target);
static const char* ZRefStateName(ZRefSearchState_t state);

/* Private variables ---------------------------------------------------------*/

/** @brief 轴当前坐标(mm) - 三轴数组（X/Y/Z） */
static float axis_position[MOTOR_AXIS_MAX] = {0.0f, 0.0f, 0.0f};

/** @brief 待完成的移动距离(mm) */
static float pending_move[MOTOR_AXIS_MAX] = {0.0f, 0.0f, 0.0f};

/** @brief 绝对目标位置(mm) */
static float target_position[MOTOR_AXIS_MAX] = {0.0f, 0.0f, 0.0f};

/** @brief 急停恢复标志位掩码 */
static uint8_t resume_flags = 0;

/** @brief 急停恢复准备标志位掩码 */
static uint8_t resume_prepare_flags = 0;

/** @brief 急停恢复准备时间戳 */
static TickType_t resume_prepare_timestamp[MOTOR_AXIS_MAX] = {0, 0, 0};

/** @brief Z轴单次运动临时速度覆盖 */
static uint8_t z_speed_override_active = 0U;
static uint16_t z_speed_override_rpm = 0U;

/** @brief 垂直轴使能时间戳 */
static TickType_t enable_timestamp[MOTOR_AXIS_MAX] = {0, 0, 0};

/** @brief 垂直轴准备中标志 */
static uint8_t vertical_axis_preparing[MOTOR_AXIS_MAX] = {0, 0, 0};

/** @brief 电机完成标志（临时，待状态机模块实现后移除） */
static uint8_t motor_done_flags = MOTOR_DONE_XYZ;

/** @brief XY 参考搜索上下文（仅 X/Y 使用，索引与 MotorAxis_t 对齐） */
static XYRefSearchContext_t xy_ref_ctx[MOTOR_AXIS_MAX] = {0};

/** @brief Z 轴参考搜索上下文（当前先承接正式回零的上参考点搜索） */
static ZRefSearchContext_t z_ref_ctx = {0};

/** @brief 最近一次 Z 参考故障原因 */
static ZReferenceFaultReason_t z_ref_fault_reason = Z_REF_FAULT_NONE;

/* -------------------------------------------------------------------------- */
/*                         按距选速策略（长距提速）                              */
/* -------------------------------------------------------------------------- */

/** @brief 按距选速切换门槛：行程≥200mm 用2倍速+2倍加减速，<200mm 用原速原加减速 */
#define SPEED_BOOST_DISTANCE_MM     200.0f

/**
  * @brief  获取指定轴的生产基准转速（1倍速锚点）
  * @note   Z 轴不参与按距选速，基准即 MOTOR_RPM_Z
  */
static uint16_t ProductionBaseRpm(MotorAxis_t axis) {
    switch (axis) {
        case MOTOR_AXIS_X: return MOTOR_PROD_BASE_RPM_X;
        case MOTOR_AXIS_Y: return MOTOR_PROD_BASE_RPM_Y;
        default:           return MOTOR_RPM_Z;
    }
}

/**
  * @brief  按距选速：长距(≥200mm)用2倍速+2倍加减速，短距(<200mm)用基准速度
  * @param  axis: 电机轴枚举
  * @param  abs_dist_mm: 本次行程绝对值 (mm)
  * @retval 无
  * @note   X/Y/Z 均生效；Z 轴上下行同速同加减速（底层按方向取值但数值统一）。
  *         仅在当前速度处于生产态（基准或2倍基准）时才切换，
  *         回零/慢搜等已设专用低速的链路不受影响；
  *         Z 参考搜索（回零主运动/补找/爬行）激活期间整体豁免。
  *         估时入口（拦截计算）与实跑入口（运动启动）共用本函数，
  *         保证 Axis_EstimateMoveTimeMs 与 Axis_MovePulses 同口径。
  */
void Production_Motor_SelectMoveSpeedPolicy(MotorAxis_t axis, float abs_dist_mm) {
    uint16_t base;
    uint16_t boosted;
    uint16_t cur;

    if (axis >= MOTOR_AXIS_MAX) {
        return;
    }

    /* Z 参考搜索激活期间（回零主运动/补找/爬行）不参与按距选速：
     * Z_HOME_MAIN_MOVE_RPM(117) 与基准值相同，若不做整体豁免，
     * 长行程回零主运动会被误判为生产态而提速 */
    if (axis == MOTOR_AXIS_Z && z_ref_ctx.active) {
        return;
    }

    base = ProductionBaseRpm(axis);
    boosted = (uint16_t)(base * 2U);
    cur = Axis_GetSpeed_RPM((Axis_ID_t)axis);

    /* 非生产态速度（回零角落搜索/慢搜/软回零钉住值/Z爬行专用值等）不干预 */
    if (cur != base && cur != boosted) {
        return;
    }

    if (abs_dist_mm >= SPEED_BOOST_DISTANCE_MM) {
        Axis_SetSpeed_RPM((Axis_ID_t)axis, boosted);
        Axis_SetRampBoost((Axis_ID_t)axis, 1U);
    } else {
        Axis_SetSpeed_RPM((Axis_ID_t)axis, base);
        Axis_SetRampBoost((Axis_ID_t)axis, 0U);
    }
}

/**
  * @brief  启动一次受软件限位约束的相对运动
  * @param  axis: 轴ID
  * @param  distance_mm: 相对位移
  * @param  use_const_speed: 1=走恒速入口, 0=走默认梯形入口
  * @param  const_rpm: 恒速模式下使用的 RPM
  * @retval Motor_Status_t 操作状态
  * @note   这是 production_motor 对 Axis_Move* 的统一收口层：
  *         负责把“软件坐标/限位/待完成位移/完成标志”这套账本先立好，
  *         再把真实脉冲运动下发到底层。这样无论普通移动、回零还是恢复续跑，
  *         上层都只维护毫米坐标口径，不直接碰脉冲世界。
  *         账本写入顺序也别乱改：
  *         target_position -> 清 done flag -> pending_move -> 下发底层运动。
  *         失败时则必须把 done flag 补回去，避免上层 WaitMultiAxis() 永久等死。
  */
static Motor_Status_t StartRelativeMoveInternal(MotorAxis_t axis,
                                                float distance_mm,
                                                uint8_t use_const_speed,
                                                uint16_t const_rpm) {
    float new_target;
    float min_pos;
    float max_pos;
    Motor_Direction_t dir;
    float abs_dist;
    uint32_t pulses;
    Motor_Status_t status;

    if (axis >= MOTOR_AXIS_MAX) {
        return MOTOR_INVALID_PARAM;
    }

    if (axis == MOTOR_AXIS_Z) {
        if (!Production_Motor_IsVerticalReady(axis)) {
            Production_Motor_FinishVertical(axis);
            taskENTER_CRITICAL();
            motor_done_flags |= (1 << axis);
            taskEXIT_CRITICAL();
            return MOTOR_NOT_ENABLED;
        }
    }

    if (Axis_GetState((Axis_ID_t)axis) == MOTOR_STATE_RUNNING) {
        return MOTOR_BUSY;
    }

    new_target = axis_position[axis] + distance_mm;

    switch (axis) {
        case MOTOR_AXIS_X:
            min_pos = MIN_POSITION_X_MM;
            max_pos = MAX_POSITION_X_MM;
            break;
        case MOTOR_AXIS_Y:
            min_pos = MIN_POSITION_Y_MM;
            max_pos = MAX_POSITION_Y_MM;
            break;
        case MOTOR_AXIS_Z:
            min_pos = MIN_POSITION_Z_MM;
            max_pos = MAX_POSITION_Z_MM;
            break;
        default:
            min_pos = 0.0f;
            max_pos = 0.0f;
            break;
    }

    if (new_target < min_pos || new_target > max_pos) {
        /* Z 参考搜索期间允许越过软件限位：回零前账本位置不可信，
         * 若按旧账本拦截，上电时 Z 停在低位将永远发不出上找运动。
         * 此时行程边界由搜索链自身（命中即停、急停/复位中止）保证 */
        if (!(axis == MOTOR_AXIS_Z && z_ref_ctx.active)) {
            taskENTER_CRITICAL();
            motor_done_flags |= (1 << axis);
            taskEXIT_CRITICAL();
            return MOTOR_INVALID_PARAM;
        }
    }

    target_position[axis] = new_target;

    taskENTER_CRITICAL();
    motor_done_flags &= ~(1 << axis);
    taskEXIT_CRITICAL();

    pending_move[axis] = distance_mm;

    dir = (distance_mm >= 0.0f) ? MOTOR_DIR_CW : MOTOR_DIR_CCW;
    abs_dist = fabsf(distance_mm);
    pulses = Distance_mm_To_Pulses(abs_dist, (Axis_ID_t)axis, dir);

    if (use_const_speed) {
        status = Axis_MovePulsesConstSpeed((Axis_ID_t)axis, pulses, dir, const_rpm);
    } else {
        if (axis == MOTOR_AXIS_Z) {
            if (z_speed_override_active) {
                Axis_SetSpeed_RPM(AXIS_Z, z_speed_override_rpm);
                z_speed_override_active = 0U;
                z_speed_override_rpm = 0U;
            } else {
                Axis_SetSpeed_RPM(AXIS_Z, MOTOR_RPM_Z);  // 统一速度，不再区分上下
            }
        }

        /* 按距选速：X/Y/Z 按本次行程距离选择 1倍/2倍速度（Z参考搜索期间内部豁免） */
        Production_Motor_SelectMoveSpeedPolicy(axis, abs_dist);

        status = Axis_MovePulses((Axis_ID_t)axis, pulses, dir);
    }

    if (status != MOTOR_OK) {
        if (status == MOTOR_BUSY) {
            return MOTOR_BUSY;
        }
        if (axis == MOTOR_AXIS_Z) {
            Production_Motor_FinishVertical(axis);
        }
        taskENTER_CRITICAL();
        motor_done_flags |= (1 << axis);
        taskEXIT_CRITICAL();
        pending_move[axis] = 0.0f;
    }

    return status;
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化生产线电机控制模块
  */
void Production_Motor_Init(void) {
    static uint8_t axis_initialized = 0;

    if (!axis_initialized) {
        /* 初始化XL9555扩展芯片（电机方向控制通过I2C扩展引脚） */
//        XL9555_Output_Init(0x0000U);

        /* 初始化三轴底层驱动 */
        Axis_Init(AXIS_X);
        Axis_Init(AXIS_Y);  // 内部会初始化Y1和Y2双路
        Axis_Init(AXIS_Z);

        /* X轴常驻使能 */
        Axis_Enable(AXIS_X);

        /* Y轴常驻使能（内部会同时使能Y1和Y2） */
        Axis_Enable(AXIS_Y);

        /* Z轴常驻使能：仅置软件 enabled 标志（EN引脚已废弃，硬件始终使能）。
         * 缺失时 Axis_MovePulses/Axis_MovePulsesConstSpeed 返回 MOTOR_NOT_ENABLED，
         * Z点动会被 ProcessVerticalAdjust 立即判 ERROR_POSITION_INVALID 锁存报警。 */
        Axis_Enable(AXIS_Z);

        /* 设置默认速度：直接用按距选速的生产基准RPM，
         * 与 Production_Motor_SelectMoveSpeedPolicy / XYRefRestoreDefaultSpeeds 同口径。
         * Y 基准钉在 400（提速前的钳位实跑值），不再随上限抬高而变。 */
        Axis_SetSpeed_RPM(AXIS_X, MOTOR_PROD_BASE_RPM_X);
        Axis_SetSpeed_RPM(AXIS_Y, MOTOR_PROD_BASE_RPM_Y);
        Axis_SetSpeed_RPM(AXIS_Z, MOTOR_RPM_Z_UP);    /* Z轴默认保留上升档，下降档在底层按方向切换 */

        /* 注册完成回调函数 */
        Axis_RegisterCallback(AXIS_X, axis_done_callback_common);
        Axis_RegisterCallback(AXIS_Y, axis_done_callback_common);  // Y1和Y2共享这个回调
        Axis_RegisterCallback(AXIS_Z, axis_done_callback_common);

        axis_initialized = 1;
    }

    motor_done_flags = MOTOR_DONE_XYZ;
    for (uint8_t axis = 0; axis < MOTOR_AXIS_MAX; axis++) {
        xy_ref_ctx[axis].active = 0U;
        xy_ref_ctx[axis].committed = 0U;
        xy_ref_ctx[axis].state = XY_REF_SEARCH_IDLE;
        xy_ref_ctx[axis].window_start_mm = 0.0f;
        xy_ref_ctx[axis].expected_ref_mm = 0.0f;
        xy_ref_ctx[axis].extend_budget_mm = 0.0f;
        xy_ref_ctx[axis].trigger_pulses = 0U;
        xy_ref_ctx[axis].trigger_tick = 0U;
    }
    ResetZReferenceContext();
}

/**
  * @brief  电机相对位移控制
  * @param  axis: 电机轴枚举
  * @param  distance_mm: 相对位移距离（mm），正值=正向，负值=反向
  * @retval Motor_Status_t 操作状态
  */
Motor_Status_t Production_Motor_MoveRelative(MotorAxis_t axis, float distance_mm) {
    return StartRelativeMoveInternal(axis, distance_mm, 0U, 0U);
}

Motor_Status_t Production_Motor_MoveRelativeConstSpeed(MotorAxis_t axis,
                                                       float distance_mm,
                                                       uint16_t rpm) {
    if (!IsXYReferenceAxis(axis)) {
        return MOTOR_INVALID_PARAM;
    }

    return StartRelativeMoveInternal(axis, distance_mm, 1U, rpm);
}

/**
  * @brief  电机回原点（单轴归零）
  * @param  axis: 电机轴枚举
  * @retval Motor_Status_t 操作状态
  * @note   这里的“回零”只是回软件零点，不等价于参考传感器校准。
  *         真正重建物理真值的流程仍然是 XY/Z 的 reference search；
  *         所以一旦系统怀疑账本脏了，应该走正式回零链，而不是只调这个接口。
  */
Motor_Status_t Production_Motor_Home(MotorAxis_t axis) {
    /* Z轴不再需要刹车检查，始终使能 */

    /* BUSY早期拦截，避免污染当前运动状态 */
    if (Axis_GetState((Axis_ID_t)axis) == MOTOR_STATE_RUNNING) {
        return MOTOR_BUSY;
    }

    /* 清除完成标志 */
    taskENTER_CRITICAL();
    motor_done_flags &= ~(1 << axis);
    taskEXIT_CRITICAL();

    /* 计算回零距离 */
    float distance = -axis_position[axis];

    /* 如果已经在零点附近，直接标记完成 */
    if (fabsf(distance) < 0.1f) {
        /* Z轴始终使能，不需要抱闸 */
        taskENTER_CRITICAL();
        motor_done_flags |= (1 << axis);
        taskEXIT_CRITICAL();
        return MOTOR_OK;
    }

    /* 记录待完成的移动距离和目标位置 */
    pending_move[axis] = distance;
    target_position[axis] = 0.0f;

    /* 计算运动方向和脉冲数 */
    Motor_Direction_t dir = (distance >= 0.0f) ? MOTOR_DIR_CW : MOTOR_DIR_CCW;
    float abs_dist = fabsf(distance);
    uint32_t pulses = Distance_mm_To_Pulses(abs_dist, (Axis_ID_t)axis, dir);

    if (axis == MOTOR_AXIS_Z) {
        if (z_speed_override_active) {
            Axis_SetSpeed_RPM(AXIS_Z, z_speed_override_rpm);
            z_speed_override_active = 0U;
            z_speed_override_rpm = 0U;
        } else {
            Axis_SetSpeed_RPM(AXIS_Z, MOTOR_RPM_Z);  // 统一速度，不再区分上下
        }
    }

    /* 启动轴运动（Y轴内部会同时启动Y1和Y2） */
    Motor_Status_t status = Axis_MovePulses((Axis_ID_t)axis, pulses, dir);

    if (status != MOTOR_OK) {
        if (status == MOTOR_BUSY) {
            return MOTOR_BUSY;
        }
        /* Z轴始终使能，不需要抱闸 */
        taskENTER_CRITICAL();
        motor_done_flags |= (1 << axis);
        taskEXIT_CRITICAL();
        pending_move[axis] = 0.0f;
    }

    return status;
}

/**
  * @brief  三轴并行归零
  */
void Production_Motor_HomeAll(void) {
    Production_Motor_Home(MOTOR_AXIS_X);
    Production_Motor_Home(MOTOR_AXIS_Y);
    Production_Motor_Home(MOTOR_AXIS_Z);
}

/**
  * @brief  检查电机是否到位
  * @param  axis: 电机轴枚举
  * @retval true=已到位, false=运动中
  */
bool Production_Motor_IsReached(MotorAxis_t axis) {
    return (motor_done_flags & (1 << axis)) != 0;
}

/**
  * @brief  立即停止指定轴（紧急冻结）
  * @note   用于传感器触发后立刻停轴，冻结当前位置
  */
void Production_Motor_StopAxis(MotorAxis_t axis) {
    if (axis >= MOTOR_AXIS_MAX) return;
    Axis_EmergencyStop((Axis_ID_t)axis);
    pending_move[axis] = 0.0f;
    target_position[axis] = axis_position[axis];
    taskENTER_CRITICAL();
    motor_done_flags |= (1 << axis);
    taskEXIT_CRITICAL();
}

/**
  * @brief  等待多轴同步到位（非阻塞检查）
  * @param  axis_mask: 轴掩码
  * @retval true=所有指定轴都已到位, false=至少有一轴未到位
  */
bool Production_Motor_WaitMultiAxis(uint8_t axis_mask) {
    return (motor_done_flags & axis_mask) == axis_mask;
}

/**
  * @brief  急停所有电机
  * @note   这里先 Freeze 再 EmergencyStop，目的是把“已经走掉的那一段”
  *         回填进 axis_position/pending_move，给后续 Resume 留一份剩余账本。
  *         但这只提供“可以普通续跑”的原材料，是否真的允许续跑，
  *         还要由状态机按业务语义继续裁决。
  */
void Production_Motor_EmergencyStop(void) {
    for (uint8_t axis = 0; axis < MOTOR_AXIS_MAX; axis++) {
        uint32_t current_pulses = 0;
        uint32_t target_pulses = 0;

        if (Axis_FreezeProgress((Axis_ID_t)axis, &current_pulses, &target_pulses)) {
            if (target_pulses > 0) {
                if (current_pulses > 1) {
                    float completed_ratio = (float)(current_pulses - 1) / (float)target_pulses;
                    float completed_distance = pending_move[axis] * completed_ratio;
                    axis_position[axis] += completed_distance;
                    pending_move[axis] -= completed_distance;
                }
                resume_flags |= (1 << axis);
            }
        }

        Axis_EmergencyStop((Axis_ID_t)axis);  // Y轴内部会同时停止Y1和Y2

        /* 仅Z轴需要关闭使能 */
        if (axis == MOTOR_AXIS_Z) {
            Production_Motor_FinishVertical((MotorAxis_t)axis);
        }
    }

    resume_prepare_flags = 0;
    for (uint8_t i = 0; i < MOTOR_AXIS_MAX; i++) {
        resume_prepare_timestamp[i] = 0;
    }
}

/**
  * @brief  恢复急停中断的电机移动
  * @note   这里只恢复“底层还有资格按剩余位移续跑”的轴：
  *         - Z 轴会先补一次松闸准备，再允许发剩余行程
  *         - 如果上层已经把某轴的 Resume 语义清掉，这里就不会再碰它
  *         所以它是一个纯底层执行器，不负责判断“该不该恢复原动作”。
  *         resume_flags 只表达“该轴还有普通续跑资格”，target_position/pending_move
  *         仍保存的是急停前那笔运动的剩余账本；若上层已改判成 safe-raise、
  *         retrack、restart-place 或正式回零，就必须先 ClearResume* 把这层资格摘掉。
  */
uint8_t Production_Motor_Resume(void) {
    for (uint8_t axis = 0; axis < MOTOR_AXIS_MAX; axis++) {
        if (resume_flags & (1 << axis)) {
            /* 仅Z轴需要垂直轴准备阶段（有刹车） */
            if (axis == MOTOR_AXIS_Z) {
                if (!(resume_prepare_flags & (1 << axis))) {
                    Motor_Status_t status = Production_Motor_PrepareVertical((MotorAxis_t)axis);
                    if (status != MOTOR_OK) {
                        RecordZReferenceFault(Z_REF_FAULT_RESUME_PREPARE_FAILED);
                        Production_Motor_FinishVertical((MotorAxis_t)axis);
                        ClearAxisResumeState((MotorAxis_t)axis);
                        return 1U;
                    }
                    resume_prepare_timestamp[axis] = osKernelGetTickCount();
                    resume_prepare_flags |= (1 << axis);
                    continue;
                }

                if (!Production_Motor_IsVerticalReady((MotorAxis_t)axis)) {
                    TickType_t elapsed = osKernelGetTickCount() - resume_prepare_timestamp[axis];
                    if (elapsed > (300)) {
                        RecordZReferenceFault(Z_REF_FAULT_RESUME_PREPARE_TIMEOUT);
                        Production_Motor_FinishVertical((MotorAxis_t)axis);
                        ClearAxisResumeState((MotorAxis_t)axis);
                        return 1U;
                    }
                    continue;
                }

                resume_prepare_flags &= ~(1 << axis);
                resume_prepare_timestamp[axis] = 0;
            }

            /* 移动阶段 */
            float remaining_distance = target_position[axis] - axis_position[axis];

            if (fabsf(remaining_distance) > 0.01f) {
                Motor_Status_t move_status =
                    Production_Motor_MoveRelative((MotorAxis_t)axis, remaining_distance);
                if (move_status != MOTOR_OK) {
                    if (axis == MOTOR_AXIS_Z) {
                        RecordZReferenceFault(Z_REF_FAULT_RESUME_MOVE_START_FAILED);
                        Production_Motor_FinishVertical((MotorAxis_t)axis);
                    }
                    ClearAxisResumeState((MotorAxis_t)axis);
                    return 1U;
                }
            } else {
                if (axis == MOTOR_AXIS_Z &&
                    z_ref_ctx.active &&
                    (z_ref_ctx.state == Z_REF_SEARCH_MAIN_MOVE ||
                     z_ref_ctx.state == Z_REF_SEARCH_LEAVING_UPPER)) {
                    z_ref_ctx.state = Z_REF_SEARCH_START_CORRECTION;
                    resume_flags &= ~(1 << axis);
                    continue;
                }
                taskENTER_CRITICAL();
                motor_done_flags |= (1 << axis);
                taskEXIT_CRITICAL();
            }

            resume_flags &= ~(1 << axis);
        }
    }

    return 0U;
}

/**
  * @brief  获取轴当前坐标
  * @note   返回的是 production_motor 维护的软件坐标真值，不是驱动器实时编码器值。
  */
void Production_Motor_GetPosition(MotorAxis_t axis, float* position_mm) {
    if (position_mm) {
        *position_mm = axis_position[axis];
    }
}

/**
  * @brief  设置轴当前坐标
  */
void Production_Motor_SetPosition(MotorAxis_t axis, float position_mm) {
    axis_position[axis] = position_mm;
}

Motor_Status_t Production_Motor_StartXYReferenceSlowSearch(MotorAxis_t axis,
                                                           float distance_mm,
                                                           uint16_t search_rpm) {
    Motor_Status_t st;

    if (!IsXYReferenceAxis(axis)) {
        return MOTOR_INVALID_PARAM;
    }

    if (distance_mm == 0.0f || search_rpm == 0U) {
        return MOTOR_INVALID_PARAM;
    }

    taskENTER_CRITICAL();

    if (Axis_GetState((Axis_ID_t)axis) == MOTOR_STATE_RUNNING) {
        taskEXIT_CRITICAL();
        return MOTOR_BUSY;
    }

    /* 新语义下，soft-home 失败后的本地找补直接从软件0点反向单段慢搜。
     * 这里把“激活上下文 + 发起恒速运动”收在同一条启动链里，
     * 避免 active 先置位、运动后下发所带来的 SafetyMonitor 竞态。 */
    xy_ref_ctx[axis].active = 1U;
    xy_ref_ctx[axis].committed = 0U;
    xy_ref_ctx[axis].state = XY_REF_SEARCH_SLOW_WINDOW;
    xy_ref_ctx[axis].window_start_mm = 0.0f;
    xy_ref_ctx[axis].expected_ref_mm = 0.0f;
    xy_ref_ctx[axis].extend_budget_mm = 0.0f;
    xy_ref_ctx[axis].trigger_pulses = 0U;
    xy_ref_ctx[axis].trigger_tick = 0U;
    ClearAxisResumeState(axis);
    st = StartRelativeMoveInternal(axis, distance_mm, 1U, search_rpm);
    if (st != MOTOR_OK && st != MOTOR_BUSY) {
        xy_ref_ctx[axis].active = 0U;
        xy_ref_ctx[axis].committed = 0U;
        xy_ref_ctx[axis].state = XY_REF_SEARCH_FAULT;
    }
    taskEXIT_CRITICAL();

    return st;
}

Motor_Status_t Production_Motor_CancelXYReferenceSearch(MotorAxis_t axis) {
    uint32_t current_pulses = 0U;
    uint32_t target_pulses = 0U;
    float completed_ratio;
    float completed_distance;

    if (!IsXYReferenceAxis(axis)) {
        return MOTOR_INVALID_PARAM;
    }

    if (!xy_ref_ctx[axis].active) {
        return MOTOR_OK;
    }

    /* 取消搜索时仍要尽量把软件坐标冻结到“已实际走过的位置”。
     * 这里沿用 Axis_FreezeProgress 返回的脉冲进度比例回填，
     * 目的是让故障/中止后的当前位置至少保持连续，不把账本直接打回起点。 */
    if (Axis_FreezeProgress((Axis_ID_t)axis, &current_pulses, &target_pulses) != 0U) {
        if ((target_pulses > 0U) && (current_pulses > 1U)) {
            completed_ratio = (float)(current_pulses - 1U) / (float)target_pulses;
            completed_distance = pending_move[axis] * completed_ratio;
            axis_position[axis] += completed_distance;
        }
    }

    Axis_EmergencyStop((Axis_ID_t)axis);
    pending_move[axis] = 0.0f;
    target_position[axis] = axis_position[axis];
    ClearAxisResumeState(axis);
    xy_ref_ctx[axis].active = 0U;
    xy_ref_ctx[axis].committed = 0U;
    xy_ref_ctx[axis].state = XY_REF_SEARCH_ABORTED;
    taskENTER_CRITICAL();
    motor_done_flags |= (1U << axis);
    taskEXIT_CRITICAL();

    return MOTOR_OK;
}

Motor_Status_t Production_Motor_CommitXYReferenceHit(MotorAxis_t axis,
                                                     float ref_mm,
                                                     uint32_t trigger_pulses,
                                                     uint32_t trigger_tick) {
    if (!IsXYReferenceAxis(axis)) {
        return MOTOR_INVALID_PARAM;
    }

    if (!xy_ref_ctx[axis].active) {
        return MOTOR_INVALID_PARAM;
    }

    /* 参考命中后立即冻结当前轴，并把软件坐标直接钉到参考真值。
     * 这里不保留普通 Resume 语义，因为参考校准本质是在“重建真值”，
     * 不是暂时停一下再按旧账本继续跑。 */
    Axis_EmergencyStop((Axis_ID_t)axis);
    axis_position[axis] = ref_mm;
    pending_move[axis] = 0.0f;
    target_position[axis] = ref_mm;
    ClearAxisResumeState(axis);

    xy_ref_ctx[axis].active = 0U;
    xy_ref_ctx[axis].committed = 1U;
    xy_ref_ctx[axis].state = XY_REF_SEARCH_DONE;
    xy_ref_ctx[axis].expected_ref_mm = ref_mm;
    xy_ref_ctx[axis].trigger_pulses = trigger_pulses;
    xy_ref_ctx[axis].trigger_tick = trigger_tick;

    taskENTER_CRITICAL();
    motor_done_flags |= (1U << axis);
    taskEXIT_CRITICAL();

    return MOTOR_OK;
}

uint8_t Production_Motor_IsXYReferenceActive(MotorAxis_t axis) {
    if (!IsXYReferenceAxis(axis)) {
        return 0U;
    }

    return xy_ref_ctx[axis].active;
}

uint8_t Production_Motor_IsXYReferenceInSlowWindow(MotorAxis_t axis) {
    if (!IsXYReferenceAxis(axis)) {
        return 0U;
    }

    return (xy_ref_ctx[axis].state == XY_REF_SEARCH_SLOW_WINDOW) ? 1U : 0U;
}

uint32_t Production_Motor_GetXYReferenceTriggerPulses(MotorAxis_t axis) {
    if (!IsXYReferenceAxis(axis)) {
        return 0U;
    }

    return xy_ref_ctx[axis].trigger_pulses;
}

/**
  * @brief  按“主运动 + 有限补找”口径启动 Z 轴上参考搜索
  * @note   这是最完整的“回上参考真值”入口，适合正式回零或需要重新确认 Z 真值的场景。
  *         调用后只负责把搜索链启动起来；真正的推进、命中提交、超时/走空判故障，
  *         都在后续的 Advance/HandleEvent 里收口。
  */
Motor_Status_t Production_Motor_StartZUpperReferenceSearch(float correction_budget_mm) {
    Motor_Status_t st;
    float distance_mm;

    if (correction_budget_mm <= 0.0f) {
        return MOTOR_INVALID_PARAM;
    }

    if (Axis_GetState(AXIS_Z) == MOTOR_STATE_RUNNING) {
        return MOTOR_BUSY;
    }

    if (!Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
        return MOTOR_NOT_ENABLED;
    }

    /* 回上参考点的口径按方案固定为：
     * - 先按当前账本朝 Z_REFERENCE_UPPER_MM 走主运动；
     * - 若主运动没命中，再向上做有限补找；
     * - 命中后以参考点为单一真值重锚定。 */
    ResetZReferenceContext();
    z_ref_ctx.active = 1U;
    z_ref_ctx.committed = 0U;
    z_ref_ctx.state = Z_REF_SEARCH_MAIN_MOVE;
    z_ref_ctx.target = Z_REF_TARGET_UPPER;
    z_ref_ctx.target_ref_mm = Z_REFERENCE_UPPER_MM;
    z_ref_ctx.correction_budget_mm = correction_budget_mm;
    ClearAxisResumeState(MOTOR_AXIS_Z);
    taskENTER_CRITICAL();
    motor_done_flags &= ~MOTOR_DONE_Z;
    taskEXIT_CRITICAL();

    distance_mm = Z_REFERENCE_UPPER_MM - axis_position[MOTOR_AXIS_Z];
    ZRefDebugLogStart("upper",
                      axis_position[MOTOR_AXIS_Z],
                      Z_REFERENCE_UPPER_MM,
                      distance_mm,
                      correction_budget_mm,
                      0.0f,
                      0U);
    /* 账本显示“已经在零点”并不代表参考链可省略。
     * 此时仍要走一段很短的向上补找，靠实体参考点确认真值，而不是盲信软件坐标。 */
    if (fabsf(distance_mm) < 0.01f) {
        z_ref_ctx.correction_start_tick = osKernelGetTickCount();
        ArmZSpeedOverride(Z_CORRECTION_SPEED_RPM);
        st = Production_Motor_MoveRelative(MOTOR_AXIS_Z, -correction_budget_mm);
        if (st == MOTOR_OK) {
            z_ref_ctx.state = Z_REF_SEARCH_CORRECTION;
            return MOTOR_OK;
        }
        z_ref_ctx.active = 0U;
        z_ref_ctx.state = Z_REF_SEARCH_FAULT;
        return st;
    }

    /* 回零主运动段钉住原速度，不跟随生产全速翻倍 */
    ArmZSpeedOverride(Z_HOME_MAIN_MOVE_RPM);
    st = Production_Motor_MoveRelative(MOTOR_AXIS_Z, distance_mm);
    if (st != MOTOR_OK) {
        if (st != MOTOR_BUSY) {
            z_ref_ctx.active = 0U;
            z_ref_ctx.state = Z_REF_SEARCH_FAULT;
        }
        return st;
    }

    return MOTOR_OK;
}

/**
  * @brief  以固定低速 creep 方式回上参考
  * @note   这条链更偏“安全收口”，不是为了快速大行程回零，而是为了在 ESTOP 恢复、
  *         PLACE/PICKUP 收尾这类场景里，把 Z 轴保守地收回到上参考真值。
  */
Motor_Status_t Production_Motor_StartZUpperReferenceCreepSearch(float max_travel_mm,
                                                                uint16_t creep_rpm) {
    Motor_Status_t st;
    float current_z = 0.0f;

    if (max_travel_mm <= 0.0f) {
        return MOTOR_INVALID_PARAM;
    }

    if (Axis_GetState(AXIS_Z) == MOTOR_STATE_RUNNING) {
        return MOTOR_BUSY;
    }

    if (!Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
        return MOTOR_NOT_ENABLED;
    }

    /* 每次启动新的上参考 creep 搜索前，先把上一轮上下文完全清掉。
     * 这样即便本轮因“起点已在上参考点”而短路完成，也不会继承上一轮的 FAULT/DONE 残留状态。 */
    ResetZReferenceContext();
    Production_Motor_GetPosition(MOTOR_AXIS_Z, &current_z);
    if (Production_Motor_IsZUpperReferenceStable()) {
        if (fabsf(current_z - Z_REFERENCE_UPPER_MM) <= Z_HOME_NEAR_ZERO_TOLERANCE_MM) {
            return Production_Motor_FinalizeZReferencePosition(Z_REFERENCE_UPPER_MM);
        }
        RecordZReferenceFault(Z_REF_FAULT_UPPER_ACTIVE_OUT_OF_TOL);
        return MOTOR_INVALID_PARAM;
    }

    z_ref_ctx.active = 1U;
    z_ref_ctx.committed = 0U;
    z_ref_ctx.state = Z_REF_SEARCH_MAIN_MOVE;
    z_ref_ctx.target = Z_REF_TARGET_UPPER;
    z_ref_ctx.target_ref_mm = Z_REFERENCE_UPPER_MM;
    z_ref_ctx.correction_budget_mm = 0.0f;
    ClearAxisResumeState(MOTOR_AXIS_Z);
    taskENTER_CRITICAL();
    motor_done_flags &= ~MOTOR_DONE_Z;
    taskEXIT_CRITICAL();

    ZRefDebugLogStart("upper-creep",
                      current_z,
                      Z_REFERENCE_UPPER_MM,
                      -max_travel_mm,
                      0.0f,
                      0.0f,
                      0U);

    ArmZSpeedOverride(creep_rpm);
    st = Production_Motor_MoveRelative(MOTOR_AXIS_Z, -max_travel_mm);
    if (st != MOTOR_OK) {
        if (st != MOTOR_BUSY) {
            z_ref_ctx.active = 0U;
            z_ref_ctx.state = Z_REF_SEARCH_FAULT;
        }
        return st;
    }

    return MOTOR_OK;
}

/**
  * @brief  启动 Z 轴下参考搜索
  * @note   和回上参考最大的区别是：起步前必须确认“已经真正离开上参考”。
  *         否则如果上参考输入还维持高电平，主运动刚起步那一下就会把旧电平误当成新命中，
  *         现场表现会很像“还没真往下走就自己认到点了”。
  */
Motor_Status_t Production_Motor_StartZLowerReferenceSearch(float target_mm,
                                                           float correction_budget_mm,
                                                           float upper_release_window_mm) {
    Motor_Status_t st;
    float distance_mm;

    if (correction_budget_mm <= 0.0f || upper_release_window_mm <= 0.0f) {
        return MOTOR_INVALID_PARAM;
    }

    if (Axis_GetState(AXIS_Z) == MOTOR_STATE_RUNNING) {
        return MOTOR_BUSY;
    }

    if (!Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
        return MOTOR_NOT_ENABLED;
    }

    /* 去下参考点比回上点多一个“先离开上点”的约束：
     * 如果起步时上参考仍为高电平，必须先确认已经真正离开上点，
     * 否则会把起步阶段的静态高电平误当成新的参考命中。 */
    ResetZReferenceContext();
    z_ref_ctx.active = 1U;
    z_ref_ctx.committed = 0U;
    z_ref_ctx.target = Z_REF_TARGET_LOWER;
    z_ref_ctx.target_ref_mm = target_mm;
    z_ref_ctx.correction_budget_mm = correction_budget_mm;
    z_ref_ctx.release_window_pulses = Distance_mm_To_Pulses(upper_release_window_mm,
                                                            AXIS_Z,
                                                            MOTOR_DIR_CW);
    if (XL9555_ReadPin(XL9555_BIT_Z_UPPER)) {  /* P05 - Z轴上限位，低电平触发 */
        z_ref_ctx.state = Z_REF_SEARCH_LEAVING_UPPER;
    } else {
        z_ref_ctx.state = Z_REF_SEARCH_MAIN_MOVE;
    }
    ClearAxisResumeState(MOTOR_AXIS_Z);
    taskENTER_CRITICAL();
    motor_done_flags &= ~MOTOR_DONE_Z;
    taskEXIT_CRITICAL();

    distance_mm = target_mm - axis_position[MOTOR_AXIS_Z];
    ZRefDebugLogStart("lower",
                      axis_position[MOTOR_AXIS_Z],
                      target_mm,
                      distance_mm,
                      correction_budget_mm,
                      upper_release_window_mm,
                      z_ref_ctx.release_window_pulses);
    /* 与回上点相同，即便账本看起来已经在目标高度，也仍要走“有限补找确认”。
     * 下参考点是物理真值，不允许只靠旧软件位置短路完成。 */
    if (fabsf(distance_mm) < 0.01f) {
        z_ref_ctx.correction_start_tick = osKernelGetTickCount();
        ArmZSpeedOverride(Z_CORRECTION_SPEED_RPM);
        st = Production_Motor_MoveRelative(MOTOR_AXIS_Z, correction_budget_mm);
        if (st == MOTOR_OK) {
            z_ref_ctx.state = Z_REF_SEARCH_CORRECTION;
            return MOTOR_OK;
        }
        z_ref_ctx.active = 0U;
        z_ref_ctx.state = Z_REF_SEARCH_FAULT;
        return st;
    }

    /* 回零主运动段钉住原速度，不跟随生产全速翻倍 */
    ArmZSpeedOverride(Z_HOME_MAIN_MOVE_RPM);
    st = Production_Motor_MoveRelative(MOTOR_AXIS_Z, distance_mm);
    if (st != MOTOR_OK) {
        if (st != MOTOR_BUSY) {
            z_ref_ctx.active = 0U;
            z_ref_ctx.state = Z_REF_SEARCH_FAULT;
        }
        return st;
    }

    return MOTOR_OK;
}

Motor_Status_t Production_Motor_MoveZToUpperReference(void) {
    float current_z = 0.0f;

    Production_Motor_GetPosition(MOTOR_AXIS_Z, &current_z);
    if (Production_Motor_IsZUpperReferenceStable()) {
        if (fabsf(current_z - Z_REFERENCE_UPPER_MM) <= Z_HOME_NEAR_ZERO_TOLERANCE_MM) {
            return Production_Motor_FinalizeZReferencePosition(Z_REFERENCE_UPPER_MM);
        }
        RecordZReferenceFault(Z_REF_FAULT_UPPER_ACTIVE_OUT_OF_TOL);
        return MOTOR_INVALID_PARAM;
    }

    return Production_Motor_StartZUpperReferenceSearch(Z_CORRECTION_BUDGET_UP_MM);
}

Motor_Status_t Production_Motor_MoveZToUpperReferenceFormalCreep(void) {
    return Production_Motor_StartZUpperReferenceCreepSearch(Z_UPPER_REF_FORMAL_CREEP_MAX_TRAVEL_MM,
                                                            Z_UPPER_REF_CREEP_RPM);
}

Motor_Status_t Production_Motor_MoveZToUpperReferenceAfterFoamPickup(void) {
    return Production_Motor_StartZUpperReferenceCreepSearch(Z_UPPER_REF_FORMAL_CREEP_MAX_TRAVEL_MM,
                                                            Z_GETFOAM_PICKUP_UPPER_REF_CREEP_RPM);
}

Motor_Status_t Production_Motor_MoveZToLowerReference(void) {
    return Production_Motor_StartZLowerReferenceSearch(Z_REFERENCE_LOWER_MM,
                                                       Z_CORRECTION_BUDGET_DOWN_MM,
                                                       Z_UPPER_REF_RELEASE_WINDOW_MM);
}

/**
  * @brief  推进当前 Z 参考搜索的小状态机
  * @note   这里只关心“参考链语义本身”：
  *         - 是否已离开上点
  *         - 是否需要切入 correction
  *         - correction 是否超时/走空
  *         它不直接负责“普通运动是否到位”，所以调用方通常还要结合
  *         IsZReferenceActive/IsReached 再做一层业务收口。
  */
ZReferenceProgress_t Production_Motor_ProcessZReferenceSearch(void) {
    Motor_Status_t st;
    TickType_t now_tick;

    if (!z_ref_ctx.active) {
        if (z_ref_ctx.state == Z_REF_SEARCH_DONE) {
            return Z_REF_PROGRESS_DONE;
        }
        if (z_ref_ctx.state == Z_REF_SEARCH_FAULT) {
            return Z_REF_PROGRESS_FAULT;
        }
        return Z_REF_PROGRESS_IDLE;
    }

    now_tick = osKernelGetTickCount();

    if (z_ref_ctx.state == Z_REF_SEARCH_LEAVING_UPPER) {
        /* 下行起步阶段，先等上参考稳定释放。
         * 如果走完释放窗口还没脱离上点，说明传感器或运动方向有问题，直接判故障。 */
        if (IsZUpperReferenceReleasedStable()) {
            ZRefDebugLogState("upper released");
            z_ref_ctx.state = Z_REF_SEARCH_MAIN_MOVE;
        } else if (Axis_GetCurrentPulses(AXIS_Z) >= z_ref_ctx.release_window_pulses) {
            ZRefDebugLogState("release stuck");
            RecordZReferenceFault(Z_REF_FAULT_RELEASE_STUCK);
            (void)Production_Motor_FaultZReferenceSearch();
            return Z_REF_PROGRESS_FAULT;
        }
    }

    if (z_ref_ctx.state == Z_REF_SEARCH_START_CORRECTION) {
        ZRefDebugLogState("start correction");
        z_ref_ctx.correction_start_tick = osKernelGetTickCount();
        if (z_ref_ctx.target == Z_REF_TARGET_UPPER) {
            /* 上参考无限搜索：一段主运动走空就按整窗口续爬下一段，
             * 直到 P05 触发命中；不再有窗口/补找/超时失败判定。
             * 传感器失效时本搜索不会自行收口，靠急停/复位中止。 */
            ArmZSpeedOverride(Z_UPPER_REF_CREEP_RPM);
            st = Production_Motor_MoveRelative(MOTOR_AXIS_Z,
                                               -Z_UPPER_REF_FORMAL_CREEP_MAX_TRAVEL_MM);
            if (st == MOTOR_OK) {
                z_ref_ctx.state = Z_REF_SEARCH_MAIN_MOVE;
                return Z_REF_PROGRESS_RUNNING;
            }
        } else {
            /* 下参考仍走低速有限补找：后续是否成功由参考事件或超时/走空判定收口 */
            ArmZSpeedOverride(Z_CORRECTION_SPEED_RPM);
            st = Production_Motor_MoveRelative(MOTOR_AXIS_Z,
                                               z_ref_ctx.correction_budget_mm);
            if (st == MOTOR_OK) {
                z_ref_ctx.state = Z_REF_SEARCH_CORRECTION;
                return Z_REF_PROGRESS_RUNNING;
            }
        }
        z_ref_ctx.active = 0U;
        z_ref_ctx.state = Z_REF_SEARCH_FAULT;
        return Z_REF_PROGRESS_FAULT;
    }

    if (z_ref_ctx.state == Z_REF_SEARCH_CORRECTION &&
        Production_Motor_IsReached(MOTOR_AXIS_Z)) {
        if (z_ref_ctx.target != Z_REF_TARGET_LOWER) {
            RecordZReferenceFault(Z_REF_FAULT_CORRECTION_MISS);
            (void)Production_Motor_FaultZReferenceSearch();
            return Z_REF_PROGRESS_FAULT;
        }
        z_ref_ctx.state = Z_REF_SEARCH_WAIT_TARGET_CONFIRM;
        z_ref_ctx.post_reached_observe_start_tick = now_tick;
        ZRefDebugLogState("wait target confirm");
        return Z_REF_PROGRESS_RUNNING;
    }

    if (z_ref_ctx.state == Z_REF_SEARCH_WAIT_TARGET_CONFIRM &&
        (now_tick - z_ref_ctx.post_reached_observe_start_tick) >=
            (Z_REF_POST_REACHED_OBSERVE_MS)) {
        if (HasConflictingZReferenceLevel()) {
            RecordZReferenceFault(Z_REF_FAULT_BOTH_ACTIVE);
            (void)Production_Motor_FaultZReferenceSearch();
            return Z_REF_PROGRESS_FAULT;
        }
        RecordZReferenceFault(Z_REF_FAULT_CORRECTION_MISS);
        (void)Production_Motor_FaultZReferenceSearch();
        return Z_REF_PROGRESS_FAULT;
    }

    if ((z_ref_ctx.state == Z_REF_SEARCH_CORRECTION ||
         z_ref_ctx.state == Z_REF_SEARCH_WAIT_TARGET_CONFIRM) &&
        (now_tick - z_ref_ctx.correction_start_tick) > (Z_CORRECTION_TIMEOUT_MS)) {
        RecordZReferenceFault(Z_REF_FAULT_CORRECTION_TIMEOUT);
        (void)Production_Motor_FaultZReferenceSearch();
        return Z_REF_PROGRESS_FAULT;
    }

    if (z_ref_ctx.state == Z_REF_SEARCH_DONE) {
        return Z_REF_PROGRESS_DONE;
    }
    if (z_ref_ctx.state == Z_REF_SEARCH_FAULT) {
        return Z_REF_PROGRESS_FAULT;
    }

    return Z_REF_PROGRESS_RUNNING;
}

/**
  * @brief  给上层状态机用的 Z 参考推进入口
  * @note   这是对 ProcessZReferenceSearch() 的业务封装：
  *         如果参考链已经结束，但底层到位标志也满足，就对上层汇总成 DONE，
  *         这样状态机不用关心“命中提交结束”还是“取消/冻结后已到位”这些细枝末节。
  */
ZReferenceProgress_t Production_Motor_AdvanceZReferenceMove(void) {
    ZReferenceProgress_t z_progress = Production_Motor_ProcessZReferenceSearch();

    if (z_progress == Z_REF_PROGRESS_DONE) {
        return Z_REF_PROGRESS_DONE;
    }

    if (z_progress == Z_REF_PROGRESS_FAULT) {
        return Z_REF_PROGRESS_FAULT;
    }

    if (!Production_Motor_IsZReferenceActive() && Production_Motor_IsReached(MOTOR_AXIS_Z)) {
        return Z_REF_PROGRESS_DONE;
    }

    return z_progress;
}

/**
  * @brief  取消当前 Z 参考搜索，但保留“已经实际走过的位置”
  * @note   取消不等于认参考成功：
  *         - 会冻结当前位置到软件账本
  *         - 会把搜索状态打成 ABORTED
  *         - 不会把当前位置强行锚定成参考真值
  *         所以调用方后续若还要恢复业务，必须自己决定是重启搜索、回上参考，
  *         还是转锁定故障。
  */
Motor_Status_t Production_Motor_CancelZReferenceSearch(void) {
    uint32_t current_pulses = 0U;
    uint32_t target_pulses = 0U;
    float completed_ratio;
    float completed_distance;

    if (!z_ref_ctx.active) {
        return MOTOR_OK;
    }

    /* Z参考搜索取消后的冻结原则与 XY 一致：
     * 保住当前已走进度，清空补找上下文，但不把当前位置强行“修正成参考真值”。 */
    if (Axis_FreezeProgress(AXIS_Z, &current_pulses, &target_pulses) != 0U) {
        if ((target_pulses > 0U) && (current_pulses > 1U)) {
            completed_ratio = (float)(current_pulses - 1U) / (float)target_pulses;
            completed_distance = pending_move[MOTOR_AXIS_Z] * completed_ratio;
            axis_position[MOTOR_AXIS_Z] += completed_distance;
        }
    }

    Axis_EmergencyStop(AXIS_Z);
    Production_Motor_FinishVertical(MOTOR_AXIS_Z);
    pending_move[MOTOR_AXIS_Z] = 0.0f;
    target_position[MOTOR_AXIS_Z] = axis_position[MOTOR_AXIS_Z];
    ClearAxisResumeState(MOTOR_AXIS_Z);
    z_ref_ctx.active = 0U;
    z_ref_ctx.committed = 0U;
    z_ref_ctx.state = Z_REF_SEARCH_ABORTED;
    taskENTER_CRITICAL();
    motor_done_flags |= MOTOR_DONE_Z;
    taskEXIT_CRITICAL();

    return MOTOR_OK;
}

/**
  * @brief  提交一次合法的 Z 参考命中
  * @note   一旦提交成功，这次搜索链就算“以参考真值收口完成”了：
  *         当前位置直接重锚定到 ref_mm，resume 语义被清掉，后续再来的同类电平
  *         要么被 ignore，要么会被当作异常触发处理。
  */
Motor_Status_t Production_Motor_CommitZReferenceHit(float ref_mm,
                                                    uint32_t trigger_pulses,
                                                    uint32_t trigger_tick) {
    ZRefDebugLogState("commit hit");
    if (z_ref_ctx.committed) {
        return MOTOR_OK;
    }
    if (!z_ref_ctx.active) {
        return MOTOR_INVALID_PARAM;
    }

    (void)Production_Motor_FinalizeZReferencePosition(ref_mm);

    z_ref_ctx.active = 0U;
    z_ref_ctx.committed = 1U;
    z_ref_ctx.state = Z_REF_SEARCH_DONE;
    z_ref_ctx.trigger_pulses = trigger_pulses;
    z_ref_ctx.trigger_tick = trigger_tick;
    taskENTER_CRITICAL();
    motor_done_flags |= MOTOR_DONE_Z;
    taskEXIT_CRITICAL();

    return MOTOR_OK;
}

/**
  * @brief  直接把当前 Z 位置收口为某个参考真值
  * @note   这是“命中已确认/人工确认已成立”后的最终落账入口。
  *         和 Cancel 最大的区别是：这里会明确把 axis_position/target_position
  *         都钉到 ref_mm，后续业务可以把它当成新真值继续用。
  */
Motor_Status_t Production_Motor_FinalizeZReferencePosition(float ref_mm) {
    Axis_EmergencyStop(AXIS_Z);
    Production_Motor_FinishVertical(MOTOR_AXIS_Z);
    axis_position[MOTOR_AXIS_Z] = ref_mm;
    pending_move[MOTOR_AXIS_Z] = 0.0f;
    target_position[MOTOR_AXIS_Z] = ref_mm;
    ClearAxisResumeState(MOTOR_AXIS_Z);
    taskENTER_CRITICAL();
    motor_done_flags |= MOTOR_DONE_Z;
    taskEXIT_CRITICAL();
    ZRefDebugLogState("finalize");
    return MOTOR_OK;
}

/**
  * @brief  将当前 Z 参考搜索判定为失败并收口
  * @note   失败后的口径和 Cancel 也不同：
  *         - 当前位置冻结
  *         - 搜索状态打成 FAULT
  *         - 不保留“可普通 Resume 续跑”的语义
  *         上层状态机看到后应转入 ERROR/RESET 链，而不是继续生产步骤。
  */
Motor_Status_t Production_Motor_FaultZReferenceSearch(void) {
    ZRefDebugLogState("fault");
    if (!z_ref_ctx.active) {
        if (z_ref_ctx.state == Z_REF_SEARCH_FAULT) {
            return MOTOR_OK;
        }
        return MOTOR_INVALID_PARAM;
    }

    Axis_EmergencyStop(AXIS_Z);
    Production_Motor_FinishVertical(MOTOR_AXIS_Z);
    pending_move[MOTOR_AXIS_Z] = 0.0f;
    target_position[MOTOR_AXIS_Z] = axis_position[MOTOR_AXIS_Z];
    ClearAxisResumeState(MOTOR_AXIS_Z);

    z_ref_ctx.active = 0U;
    z_ref_ctx.committed = 0U;
    z_ref_ctx.state = Z_REF_SEARCH_FAULT;
    taskENTER_CRITICAL();
    motor_done_flags |= MOTOR_DONE_Z;
    taskEXIT_CRITICAL();

    return MOTOR_OK;
}

uint8_t Production_Motor_IsZReferenceActive(void) {
    return z_ref_ctx.active;
}

/**
  * @brief  按当前 Z 参考上下文解释一次参考事件
  * @note   这不是“任何上/下参考高电平都算命中”的傻提交：
  *         当前 target、state、方向语义只要对不上，就会被打成 UNEXPECTED_*，
  *         然后故障收口。这样做的目的就是把串线、抖动、错方向命中和
  *         “真正该认的参考点”严格区分开。
  *         调用时序上，它默认 SafetyMonitor 已经先做过：
  *         1. 去抖
  *         2. 双参考同时高的硬故障过滤
  *         3. 已完成搜索后的重复电平忽略判断
  *         到这里关注点就只剩“当前这次事件在 Z 参考语义里到底算不算合法命中”。
  */
ZReferenceEventResult_t Production_Motor_HandleZReferenceEvent(uint16_t gpio_pin,
                                                               uint32_t trigger_pulses,
                                                               uint32_t trigger_tick) {
    if (!z_ref_ctx.active) {
        return Z_REF_EVENT_IGNORED;
    }

    if (gpio_pin == Z_REF_UPPER_Pin) {
        if (z_ref_ctx.target == Z_REF_TARGET_UPPER) {
            if (Production_Motor_CommitZReferenceHit(Z_REFERENCE_UPPER_MM,
                                                     trigger_pulses,
                                                     trigger_tick) == MOTOR_OK) {
                return Z_REF_EVENT_COMMITTED;
            }
            return Z_REF_EVENT_FAULT;
        }

        if (z_ref_ctx.state == Z_REF_SEARCH_LEAVING_UPPER) {
            return Z_REF_EVENT_IGNORED;
        }

        RecordZReferenceFault(Z_REF_FAULT_UNEXPECTED_UPPER_HIT);
        (void)Production_Motor_FaultZReferenceSearch();
        return Z_REF_EVENT_FAULT;
    }

    if (gpio_pin == Z_REF_LOWER_Pin) {
        if (z_ref_ctx.target == Z_REF_TARGET_LOWER &&
            z_ref_ctx.state != Z_REF_SEARCH_LEAVING_UPPER) {
            if (Production_Motor_CommitZReferenceHit(z_ref_ctx.target_ref_mm,
                                                     trigger_pulses,
                                                     trigger_tick) == MOTOR_OK) {
                return Z_REF_EVENT_COMMITTED;
            }
        }

        RecordZReferenceFault(Z_REF_FAULT_UNEXPECTED_LOWER_HIT);
        (void)Production_Motor_FaultZReferenceSearch();
        return Z_REF_EVENT_FAULT;
    }

    return Z_REF_EVENT_IGNORED;
}

/**
  * @brief  判断某个 Z 参考事件是否属于“已完成搜索后的重复电平”，可直接忽略
  * @note   这是给 SafetyMonitor 的降噪口：
  *         同一个参考点刚收口完时，输入脚可能还会保持高电平或重复进 EXTI。
  *         这类事件如果不挡住，上层会把“刚认完真值的稳定高电平”误判成异常触发。
  *         它和 HandleZReferenceEvent() 的分工是：
  *         - ShouldIgnore: 先挡掉“已知无意义的重复事件”
  *         - HandleEvent: 再判断“剩下的这次事件在当前搜索链里是否合法”
  */
uint8_t Production_Motor_ShouldIgnoreZReferenceEvent(uint16_t gpio_pin) {
    float current_z = axis_position[MOTOR_AXIS_Z];

    if (z_ref_ctx.state != Z_REF_SEARCH_DONE) {
        return 0U;
    }

    if (gpio_pin == Z_REF_UPPER_Pin &&
        z_ref_ctx.target == Z_REF_TARGET_UPPER &&
        fabsf(current_z - Z_REFERENCE_UPPER_MM) <= Z_HOME_NEAR_ZERO_TOLERANCE_MM) {
        return 1U;
    }

    if (gpio_pin == Z_REF_LOWER_Pin &&
        z_ref_ctx.target == Z_REF_TARGET_LOWER &&
        fabsf(current_z - z_ref_ctx.target_ref_mm) <= Z_HOME_NEAR_ZERO_TOLERANCE_MM) {
        return 1U;
    }

    return 0U;
}

ZReferenceFaultReason_t Production_Motor_GetZReferenceFaultReason(void) {
    return z_ref_fault_reason;
}

void Production_Motor_SetZReferenceFaultReason(ZReferenceFaultReason_t reason) {
    z_ref_fault_reason = reason;
}

/**
  * @brief  将当前位置重新标定为软件零点
  * @note   这是一次“整套软件账本清零”，不只是把 axis_position 写成 0。
  *         resume/reference/prepare 相关上下文也一起清掉，避免旧恢复语义挂到新零点上。
  */
Motor_Status_t Production_Motor_SetCurrentPositionAsZero(void) {
    for (uint8_t axis = 0; axis < MOTOR_AXIS_MAX; axis++) {
        if (Axis_GetState((Axis_ID_t)axis) == MOTOR_STATE_RUNNING) {
            return MOTOR_BUSY;
        }
    }

    taskENTER_CRITICAL();
    for (uint8_t axis = 0; axis < MOTOR_AXIS_MAX; axis++) {
        axis_position[axis] = 0.0f;
        target_position[axis] = 0.0f;
        pending_move[axis] = 0.0f;
        enable_timestamp[axis] = 0;
        resume_prepare_timestamp[axis] = 0;
    }
    motor_done_flags = MOTOR_DONE_XYZ;
    resume_flags = 0;
    resume_prepare_flags = 0;
    taskEXIT_CRITICAL();

    vertical_axis_preparing[MOTOR_AXIS_Z] = 0;
    Production_Motor_FinishVertical(MOTOR_AXIS_Z);
    for (uint8_t axis = 0; axis < MOTOR_AXIS_MAX; axis++) {
        xy_ref_ctx[axis].active = 0U;
        xy_ref_ctx[axis].committed = 0U;
        xy_ref_ctx[axis].state = XY_REF_SEARCH_IDLE;
        xy_ref_ctx[axis].window_start_mm = 0.0f;
        xy_ref_ctx[axis].expected_ref_mm = 0.0f;
        xy_ref_ctx[axis].extend_budget_mm = 0.0f;
        xy_ref_ctx[axis].trigger_pulses = 0U;
        xy_ref_ctx[axis].trigger_tick = 0U;
    }
    ResetZReferenceContext();

    return MOTOR_OK;
}

/**
  * @brief  准备垂直轴运动（仅Z轴需要，有刹车延时）
  * @note   这个函数只负责“拉使能并开始计时松闸窗口”，不代表 Z 已经能安全发脉冲。
  *         真正能不能动，还得再由 IsVerticalReady() 用延时口径确认一次。
  */
Motor_Status_t Production_Motor_PrepareVertical(MotorAxis_t axis) {
    /* 所有电机始终使能，无需松闸准备，直接返回成功 */
    (void)axis;
    return MOTOR_OK;
}

/**
  * @brief  完成垂直轴运动
  * @note   所有电机始终使能，无需抱闸，空操作
  */
void Production_Motor_FinishVertical(MotorAxis_t axis) {
    /* 所有电机始终使能，无需抱闸，空操作 */
    (void)axis;
}

/**
  * @brief  检查垂直轴是否准备好运动
  * @note   所有电机始终使能，始终就绪
  */
bool Production_Motor_IsVerticalReady(MotorAxis_t axis) {
    /* 所有电机始终使能，始终就绪 */
    (void)axis;
    return true;
}

/* ========== XY 使能联动（Z上限位 P05 + 状态门控 + 限位锁存） ========== */

/** @brief XY限位失能锁存标志：1=被限位事件锁死，须上位机复位才解除 */
static uint8_t xy_limit_latched = 0U;

/**
  * @brief  XY 限位触发锁存：急停 + 失能 XY，锁存报警现场
  * @note   由安全监控任务在非回零状态确认限位压住后调用；
  *         解除唯一入口是 Production_Motor_ClearXYLimitFault（上位机复位链）
  */
void Production_Motor_LatchXYLimitFault(void) {
    xy_limit_latched = 1U;
    Production_Motor_EmergencyStop();   /* 先停脉冲，再切失能 */
    Axis_Disable(AXIS_X);
    Axis_Disable(AXIS_Y);
}

void Production_Motor_ClearXYLimitFault(void) {
    xy_limit_latched = 0U;
}

uint8_t Production_Motor_IsXYLimitLatched(void) {
    return xy_limit_latched;
}

/**
  * @brief  XY 使能联动评估（由状态机任务每轮泵一次）
  * @param  xy_required: 1=当前状态需要XY参与（TRACK/MOVE），全程保持使能
  * @note   使能条件：无锁存 且 (Z上限位P05触发 或 xy_required)。
  *         失能切换只在 X/Y 都空闲时执行——运动中切 EN 会掉力，账本与实物错位。
  *         P05 读数走 XL9555 缓存（低电平=触发）；读不到按未触发处理（失效安全）。
  */
void Production_Motor_UpdateXYEnable(uint8_t xy_required) {
    if (xy_limit_latched) {
        Axis_Disable(AXIS_X);
        Axis_Disable(AXIS_Y);
        return;
    }
    if (XL9555_ReadPin(XL9555_BIT_Z_UPPER) || xy_required) {
        Axis_Enable(AXIS_X);
        Axis_Enable(AXIS_Y);
        return;
    }
    if (Axis_GetState(AXIS_X) != MOTOR_STATE_RUNNING &&
        Axis_GetState(AXIS_Y) != MOTOR_STATE_RUNNING) {
        Axis_Disable(AXIS_X);
        Axis_Disable(AXIS_Y);
    }
}

/**
  * @brief  获取电机完成标志（临时接口）
  * @note   待状态机模块实现后，此接口将被移除
  */
uint8_t Production_Motor_GetDoneFlags(void) {
    return motor_done_flags;
}

/**
  * @brief  设置电机完成标志（临时接口）
  * @note   待状态机模块实现后，此接口将被移除
  */
void Production_Motor_SetDoneFlags(uint8_t flags) {
    taskENTER_CRITICAL();
    motor_done_flags = flags;
    taskEXIT_CRITICAL();
}

/**
  * @brief  清除急停恢复标志
  * @note   这是“整机都不允许再按普通剩余位移续跑”时用的总闸口，
  *         常见于 ESTOP 后转正式回零、切校准链、或业务语义已经改道的场景。
  *         它只取消 resume 资格，不回滚 target_position/pending_move；
  *         位置账本该怎么收口，要由调用方自己的后续链路负责。
  */
void Production_Motor_ClearResume(void) {
    resume_flags = 0;
    resume_prepare_flags = 0;
    for (uint8_t i = 0; i < MOTOR_AXIS_MAX; i++) {
        resume_prepare_timestamp[i] = 0;
    }
}

/**
  * @brief  清除单轴的急停恢复语义
  * @note   适合只把某一轴从普通 Resume 链里摘出来，而保留别的轴继续恢复。
  *         典型场景是 Z 改走 reference/safe raise，而 XY 仍可按原账本恢复。
  */
void Production_Motor_ClearResumeAxis(MotorAxis_t axis) {
    if (axis >= MOTOR_AXIS_MAX) {
        return;
    }

    ClearAxisResumeState(axis);
}

/**
  * @brief  阻塞确认上参考输入是否稳定保持有效
  * @note   这是给任务上下文用的稳态确认口，不适合在中断里调。
  *         它的目标不是追求最快，而是把“边沿刚到、信号还在抖”的误判压下去。
  */
uint8_t Production_Motor_IsZUpperReferenceStable(void) {
    if (!XL9555_ReadPin(XL9555_BIT_Z_UPPER)) {  /* P05 - Z轴上限位未激活 */
        return 0U;
    }

    osDelay(Z_REF_STABLE_CONFIRM_MS);
    return XL9555_ReadPin(XL9555_BIT_Z_UPPER) ? 1U : 0U;  /* 低电平触发 */
}

/* Private functions ---------------------------------------------------------*/

/* XY 参考搜索只对 X/Y 轴成立；单独抽 helper 是为了把这种轴种类判断收口，
 * 避免上层到处手写 axis==X || axis==Y。 */
static uint8_t IsXYReferenceAxis(MotorAxis_t axis) {
    return (axis == MOTOR_AXIS_X || axis == MOTOR_AXIS_Y) ? 1U : 0U;
}

/* 只清某轴的普通 Resume 资格，不碰 axis_position/pending_move/target_position 这些位置真值。
 * 也就是说这不是“回滚该轴所有现场”，只是禁止它继续按旧剩余位移续跑。 */
static void ClearAxisResumeState(MotorAxis_t axis) {
    resume_flags &= ~(1U << axis);
    resume_prepare_flags &= ~(1U << axis);
    resume_prepare_timestamp[axis] = 0;
}

static void ResetZReferenceContext(void) {
    /* 每次开始新的 Z 参考链前都要把上下文完全清干净：
     * 旧的触发脉冲、超时起点、速度覆盖、故障原因都不能串到下一轮。 */
    z_ref_ctx.active = 0U;
    z_ref_ctx.committed = 0U;
    z_ref_ctx.state = Z_REF_SEARCH_IDLE;
    z_ref_ctx.target = Z_REF_TARGET_NONE;
    z_ref_ctx.target_ref_mm = 0.0f;
    z_ref_ctx.correction_budget_mm = 0.0f;
    z_ref_ctx.release_window_pulses = 0U;
    z_ref_ctx.correction_start_tick = 0U;
    z_ref_ctx.post_reached_observe_start_tick = 0U;
    z_ref_ctx.trigger_pulses = 0U;
    z_ref_ctx.trigger_tick = 0U;
    z_speed_override_active = 0U;
    z_speed_override_rpm = 0U;
    z_ref_fault_reason = Z_REF_FAULT_NONE;
    /* Z 参考搜索链全程用原始加减速，清掉生产态残留的 boost 标志 */
    Axis_SetRampBoost(AXIS_Z, 0U);
}

static void ArmZSpeedOverride(uint16_t rpm) {
    z_speed_override_active = 1U;
    z_speed_override_rpm = rpm;
}

static void RecordZReferenceFault(ZReferenceFaultReason_t reason) {
    z_ref_fault_reason = reason;
}

static void ZRefDebugLogStart(const char* action,
                              float current_z,
                              float target_mm,
                              float distance_mm,
                              float correction_budget_mm,
                              float release_window_mm,
                              uint32_t release_window_pulses) {
    char buf[192];

    snprintf(buf,
             sizeof(buf),
             "[Z REF DBG] %s start pos=%.3f target=%.3f dist=%.3f corr=%.3f rel=%.3fmm(%lu) upper=%u lower=%u\r\n",
             action,
             current_z,
             target_mm,
             distance_mm,
             correction_budget_mm,
             release_window_mm,
             (unsigned long)release_window_pulses,
             (unsigned int)XL9555_ReadPin(XL9555_BIT_Z_UPPER),   /* P05 - Z轴上限位 */
             (unsigned int)XL9555_ReadPin(XL9555_BIT_Z_LOWER));  /* P01 - Z轴下限位 */
    Shell_Print(buf);
}

static void ZRefDebugLogState(const char* tag) {
    char buf[224];

    snprintf(buf,
             sizeof(buf),
             "[Z REF DBG] %s state=%s target=%s pos=%.3f cur_pulses=%lu rel_limit=%lu upper=%u lower=%u fault=%u\r\n",
             tag,
             ZRefStateName(z_ref_ctx.state),
             ZRefTargetName(z_ref_ctx.target),
             axis_position[MOTOR_AXIS_Z],
             (unsigned long)Axis_GetCurrentPulses(AXIS_Z),
             (unsigned long)z_ref_ctx.release_window_pulses,
             (unsigned int)XL9555_ReadPin(XL9555_BIT_Z_UPPER),   /* P05 - Z轴上限位 */
             (unsigned int)XL9555_ReadPin(XL9555_BIT_Z_LOWER),   /* P01 - Z轴下限位 */
             (unsigned int)z_ref_fault_reason);
    Shell_Print(buf);
}

static const char* ZRefTargetName(ZRefTarget_t target) {
    switch (target) {
        case Z_REF_TARGET_UPPER:
            return "upper";
        case Z_REF_TARGET_LOWER:
            return "lower";
        default:
            return "none";
    }
}

static const char* ZRefStateName(ZRefSearchState_t state) {
    switch (state) {
        case Z_REF_SEARCH_IDLE:
            return "idle";
        case Z_REF_SEARCH_LEAVING_UPPER:
            return "leaving_upper";
        case Z_REF_SEARCH_MAIN_MOVE:
            return "main_move";
        case Z_REF_SEARCH_START_CORRECTION:
            return "start_correction";
        case Z_REF_SEARCH_CORRECTION:
            return "correction";
        case Z_REF_SEARCH_WAIT_TARGET_CONFIRM:
            return "wait_target_confirm";
        case Z_REF_SEARCH_DONE:
            return "done";
        case Z_REF_SEARCH_ABORTED:
            return "aborted";
        case Z_REF_SEARCH_FAULT:
            return "fault";
        default:
            return "unknown";
    }
}

static uint8_t IsZUpperReferenceReleasedStable(void) {
    if (XL9555_ReadPin(XL9555_BIT_Z_UPPER)) {  /* P05 - Z轴上限位已激活 */
        return 0U;
    }

    osDelay(Z_REF_RELEASE_DEBOUNCE_MS);
    return !XL9555_ReadPin(XL9555_BIT_Z_UPPER) ? 1U : 0U;  /* 确认已释放 */
}

static uint8_t HasConflictingZReferenceLevel(void) {
    if (z_ref_ctx.target == Z_REF_TARGET_LOWER) {
        return XL9555_ReadPin(XL9555_BIT_Z_UPPER) ? 1U : 0U;  /* P05 - 回下时上限位不应激活 */
    }

    if (z_ref_ctx.target == Z_REF_TARGET_UPPER) {
        return XL9555_ReadPin(XL9555_BIT_Z_LOWER) ? 1U : 0U;  /* P01 - 回上时下限位不应激活 */
    }

    return 0U;
}

/**
  * @brief  统一的轴完成回调函数（在中断上下文中调用）
 */
static void axis_done_callback_common(Axis_ID_t axis) {
    MotorAxis_t motor_axis = (MotorAxis_t)axis;

    /* 更新坐标 */
    axis_position[motor_axis] += pending_move[motor_axis];
    pending_move[motor_axis] = 0.0f;
    if (xy_ref_ctx[motor_axis].active &&
        xy_ref_ctx[motor_axis].state == XY_REF_SEARCH_MOVE_TO_WINDOW) {
        /* XY窗口前沿到位后，不在中断里直接继续发下一段运动，
         * 只切状态，留给状态机线程决定何时降速并启动窗口搜索。 */
        xy_ref_ctx[motor_axis].state = XY_REF_SEARCH_SLOW_WINDOW;
        return;
    }
    if (motor_axis == MOTOR_AXIS_Z &&
        z_ref_ctx.active &&
        (z_ref_ctx.state == Z_REF_SEARCH_MAIN_MOVE ||
         z_ref_ctx.state == Z_REF_SEARCH_LEAVING_UPPER)) {
        /* Z主运动完成不等于参考收口完成。
         * 中断回调这里只负责把流程推进到“准备补找”，最终是否成功仍由任务上下文判定。
         * 上参考搜索不设失败上限：一段走空只切状态，由任务上下文续爬下一段 */
        z_ref_ctx.state = Z_REF_SEARCH_START_CORRECTION;
        return;
    }

    /* 设置完成标志 */
    UBaseType_t uxSavedInterruptStatus = taskENTER_CRITICAL_FROM_ISR();
    motor_done_flags |= (1 << motor_axis);
    taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);

    /* 仅Z轴运动完成后需要禁用（有刹车） */
    if (motor_axis == MOTOR_AXIS_Z) {
        Production_Motor_FinishVertical(motor_axis);
    }
}
