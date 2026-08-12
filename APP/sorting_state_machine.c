/**
  ******************************************************************************
  * @file           : sorting_state_machine.c
  * @brief          : 分拣状态机模块实现
  ******************************************************************************
  * @attention
  *
  * 本模块实现分拣系统的核心状态机：
  *
  * 工作状态流程：
  * IDLE → TRACK → PICKUP → MOVE → PLACE → GETFOAM → COVER → IDLE
  *
  * 系统状态：
  * STANDBY / RUNNING / PAUSE / HOMING / ERROR / ESTOP
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "sorting_state_machine.h"
#include "rival_protocol.h"
#include "modbus_sensor.h"
#include "XL9555.h"
#include "main.h"
#include "motor.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <math.h>

/*
 * ============================= 阅读地图 ==================================
 *
 * 这份文件虽然名字叫 state_machine，但它不只是“几个状态切换分支”。
 * 它同时承接了四类职责：
 *
 * 1. 主生产链
 *    IDLE -> TRACK -> PICKUP -> MOVE -> PLACE -> GETFOAM -> COVER -> IDLE
 *
 * 2. 控制链
 *    START / PAUSE / RESET / ESTOP / HOMING / 手动调整 / 上位机命令受理
 *
 * 3. 真值维护链
 *    样品队列推进、皮带改速重规划、XY参考校准、Z参考收口、故障快照
 *
 * 4. 异常恢复链
 *    ESTOP 后继续 / 重追 / safe-raise，或 RESET 后正式恢复
 *
 * 推荐阅读顺序：
 * - 先看 SortingStateMachine_Run()，搞清每轮主循环先做什么
 * - 再看 State_Idle()/State_Track()，这是样品处理主入口
 * - 然后看 PICKUP/MOVE/PLACE/GETFOAM/COVER，理解一颗样品完整工艺
 * - 最后再看 ESTOP/RESET/HOMING/XYRef，这些是现场异常时怎么收口
 *
 * 这文件里最容易看晕的，不是单个 if，而是几组字段语义容易串：
 * - current_sample / sample_queue:
 *   一个是“当前运行态镜像”，一个是“账本里的样品记录”
 * - pause_pending / pause_context_*:
 *   不是立刻停，而是“当前样品正常收尾后要不要暂停，以及为什么”
 * - reset_* / estop_*:
 *   前者服务 RESET 恢复链，后者服务 ESTOP 后继续/重追/安全抬升
 * - xy_ref_*:
 *   是 XY 参考校准的独立子状态机，不等于主 work_state
 * ========================================================================
 */

/* 真空电磁阀硬件定义
 * 当前改为PF9直驱继电器：高电平=关闭，低电平=吸附。
 * 保留VacuumOn/VacuumOff业务抽象，上层状态机语义不变。
 */
#define VACUUM_RELAY_Port      VACUUM_RELAY_GPIO_Port
#define VACUUM_RELAY_Pin_LOCAL VACUUM_RELAY_Pin

/* Private defines -----------------------------------------------------------*/
/* 上电启动模式开关：
 * 1 = 上电自动执行回零流程，成功后进入待机（正式产线配置）
 * 0 = 跳过自动回零，上电直接进待机（裸板调试用）
 * 注意：未接 X/Y 原点光电传感器时必须置 0，否则低电平假触发会导致
 *       回零失败、系统锁死进 ERROR 状态（上位机显示 ALARM）。
 *       置 0 时坐标为软件记账值，未经真实机械原点校准，仅可用于通信/点动调试。 */
#define AUTO_HOMING_ON_BOOT         1

#define Z_SAFE_HEIGHT            0.0f    /**< 软件安全位；当前与Z_REFERENCE_UPPER_MM保持一致，仅用于状态机语义表达 */
#define VACUUM_SUCTION_DELAY_MS  300U    /**< 真空开启后的吸附稳定等待时间 (ms) */
#define VACUUM_RELEASE_DELAY_MS  300U    /**< 真空关闭后的释放稳定等待时间 (ms) */
#define MOVE_SETTLE_DELAY_MS      500U    /**< XY到位后电机稳定等待时间 (ms)，确保机械振动收敛且测距传感器稳定后再读取 */
#define RIVAL_SAMPLE_ZONE_COMPENSATION_DISTANCE_MM 3U  /**< 样品放入样品区后的补偿距离 (mm) */
/* PICKUP_FIXED_DESCENT_MM 已移至 production_types.h（拦截计算器估算下降时间也要用） */

/* Modbus 测距传感器 → Z 轴动态下降距离转换参数
 * 说明：侧链升降平台已移除，改为由主控通过 Modbus 测距传感器读取目标区域高度，
 *       再换算成 Z 轴实际下降距离。 */
#define SENSOR_HEIGHT_OFFSET_MM         60.0f   /**< 传感器安装高度偏移(mm)：传感器比吸盘高60mm，实际距离 = 读数 - 60mm */
#define MODBUS_Z_DESCENT_OFFSET_MM      (-100.0f) /**< 传感器读数到实际下降距离的偏移量(mm)：下降距离 = 测距值 - 100mm，留10cm安全余量 */
#define MODBUS_Z_DESCENT_MIN_MM         2.0f    /**< 最小安全下降距离(mm)，防止误触或读数异常导致撞机 */
#define MODBUS_Z_READ_TIMEOUT_MS        1000U   /**< Modbus读数超时时间(ms) */
#define MODBUS_SENSOR_STABLE_DELAY_MS   250U    /**< Modbus测距传感器稳定等待时间 (ms)：每次发起读取前需等待传感器稳定 */

/* 状态超时时间定义（ms） */
#define TIMEOUT_IDLE_MS         60000   /**< IDLE状态超时 (60秒) */
#define TIMEOUT_TRACK_MS        10000   /**< TRACK状态超时 (10秒) */
#define TIMEOUT_PICKUP_MS       5000    /**< PICKUP状态超时 (5秒) */
#define TIMEOUT_MOVE_MS         10000   /**< MOVE状态超时 (10秒) */
#define TIMEOUT_PLACE_MS        5000    /**< PLACE状态超时 (5秒) */
#define TIMEOUT_GETFOAM_MS      10000   /**< GETFOAM状态超时 (10秒) */
#define TIMEOUT_COVER_MS        10000   /**< COVER状态超时 (10秒) */
#define TRACK_REPLAN_MIN_INTERVAL_MS   50U    /**< TRACK重规划最小间隔，防止连续改速时一轮循环内反复重算 */
#define TRACK_REPLAN_SPEED_DELTA_MM_S  2.0f   /**< 触发TRACK重规划的绝对速度变化阈值 (mm/s) */
#define TRACK_REPLAN_SPEED_DELTA_RATIO 0.05f  /**< 触发TRACK重规划的相对速度变化阈值（相对旧速度比例） */
#define TRACK_REPLAN_TARGET_DELTA_MM   20.0f  /**< 新旧拦截点偏移小于该值时不改目标，避免为小抖动频繁修正 */
#define TRACK_REPLAN_GUARD_MS          150U   /**< 距离下压窗口过近时的保护裕量，避免来不及改目标又强行重规划 */
#define XY_REF_IDLE_ARM_MS             500U     /**< 空闲持续达到该时间后，才允许发起自动维护校准 */
#define XY_REF_PROCESSED_THRESHOLD     200U     /**< 距上次成功校准后累计处理样品数达到该值，允许触发维护校准 */
#define XY_REF_MAX_INTERVAL_MS         600000U  /**< 距上次成功校准的最长允许间隔；超时后空闲时优先补校 */
#define X_REF_WINDOW_START_MM          10.0f    /**< X轴正式/维护校准接近段的窗口前沿坐标绝对值 */
#define Y_REF_WINDOW_START_MM          10.0f    /**< Y轴正式/维护校准接近段的窗口前沿坐标绝对值 */
#define X_REF_EXTEND_BUDGET_MM         10.0f    /**< X轴已到软件预期零点仍未命中后的最大有限补找预算 */
#define Y_REF_EXTEND_BUDGET_MM         10.0f    /**< Y轴已到软件预期零点仍未命中后的最大有限补找预算 */
#define XY_REF_NEAR_ZERO_TOLERANCE_MM  2.0f     /**< 允许直接短路认定“当前已在XY零点”的位置容差 */
/* XY_REF_DEBOUNCE_MS 已移至 sorting_state_machine.h */
#define XY_REF_SOFT_HOME_SETTLE_MS     200U     /**< XY软件回零到位后的静稳确认窗口：
                                                     不是“死等200ms后只读一次”，
                                                     而是到位后最多观察200ms；
                                                     期间一旦光电稳定有效就直接认零，
                                                     只有整窗都没命中才进入现有找补链 */
#define X_REF_SEARCH_RPM               30U      /**< X轴低速认点/补找阶段的搜索RPM */
#define Y_REF_SEARCH_RPM               60U      /**< Y轴低速认点/补找阶段的搜索RPM；先保守降速压住短距过冲 */
#define XY_SOFT_HOME_SPEED_X_RPM       187U     /**< XY软回零主运动段X轴速度：钉住翻倍前生产默认值(333mm/s)，回零不跟随提速 */
#define XY_SOFT_HOME_SPEED_Y_RPM       381U     /**< XY软回零主运动段Y轴速度：钉住翻倍前生产默认值(666mm/s)，回零不跟随提速 */
#define XY_REF_ABORT_REASON_NONE       0U       /**< 本轮XY校准未记录中止原因 */
#define XY_REF_ABORT_REASON_SAMPLE     1U       /**< 自动维护校准被新样品到来打断 */
#define XY_REF_ABORT_REASON_ESTOP      2U       /**< 自动维护校准被ESTOP打断 */
#define Z_HOME_NEAR_ZERO_TOLERANCE_MM  2.0f     /**< 状态机侧判断“当前已在Z零点附近”的容差 */
#define MANUAL_VERTICAL_ADJUST_TIMEOUT_MS 15000U /**< 手动0x14垂直调整整轮超时护栏（准备/运动/参考回零共用） */
#define MANUAL_AXIS_ADJUST_TIMEOUT_MS     10000U /**< 手动0x15/0x16单轴位移整轮超时护栏 */

/* 调试观察开关：验证视觉帧 zone_id 等字段时保持启用，
 * 验证完把下一行注释掉重新编译，整块代码随预处理消失，零残留 */
#define DEBUG_ZONE_WATCH
#ifdef DEBUG_ZONE_WATCH
typedef struct {
    uint8_t zone_id;      /**< 物料种类ID */
    float   camera_x;     /**< 视觉X坐标 (mm) */
    float   length_x;     /**< 物料X方向尺寸 (mm) */
    float   width_y;      /**< 物料Y方向尺寸 (mm) */
} DbgZoneRecord_t;

static DbgZoneRecord_t g_dbg_zone_record[2];   /**< [0]=上上一帧, [1]=上一帧，供Watch同屏对比 */
static uint32_t        g_dbg_zone_frame_count; /**< 累计收到的视觉帧数（不涨=帧没到达） */
#endif
#define RIVAL_HOMING_COMPLETE_DELAY_MS    400U   /**< Z回零完成后延迟发送0x78，给区域升降触发留出机械收敛裕量 */
#define RIVAL_RESUME_READY_TIMEOUT_MS   50000U   /**< START 已进入升降等待链后，READY_TO_RUN 最大等待时间 */

/* Private function prototypes -----------------------------------------------*/
static void State_Idle(SortingStateMachine_t* sm);
static void State_Track(SortingStateMachine_t* sm);
static void State_Pickup(SortingStateMachine_t* sm);
static void State_Move(SortingStateMachine_t* sm);
static void State_Place(SortingStateMachine_t* sm);
static void State_GetFoam(SortingStateMachine_t* sm);
static void State_Cover(SortingStateMachine_t* sm);

static void EnterState(SortingStateMachine_t* sm, WorkState_t new_state);
static void ResetWorkSteps(SortingStateMachine_t* sm);
static uint8_t RemoveCurrentSampleFromQueue(SortingStateMachine_t* sm, uint8_t* zone_id);
static void ClearCurrentSampleContext(SortingStateMachine_t* sm);
static void ClearPauseContext(SortingStateMachine_t* sm);
static uint8_t ShouldSkipFoamFlowOnZoneFull(const SortingStateMachine_t* sm);
static void CompleteCurrentSampleAndHandlePause(SortingStateMachine_t* sm);
static void AbortCurrentSample(SortingStateMachine_t* sm, ErrorCode_t error, uint8_t complete_reason);
static void EnterLatchedFault(SortingStateMachine_t* sm, ErrorCode_t error);
static void ClearFaultDetailSnapshot(SortingStateMachine_t* sm);
static void CaptureFaultDetailSnapshot(SortingStateMachine_t* sm, ErrorCode_t error);
static void BuildFaultDetail(const SortingStateMachine_t* sm,
                             ErrorCode_t error,
                             uint8_t* detail_domain,
                             uint8_t* detail_code,
                             uint8_t* detail_axis);
static void ClearResetRetryConfirmFlag(SortingStateMachine_t* sm);
static uint8_t ShouldUseManualConfirmReset(const SortingStateMachine_t* sm);
static void ClearRivalResumeGate(SortingStateMachine_t* sm);
static uint8_t IsRivalResumeBusyTransition(const SortingStateMachine_t* sm);
static void NotifyHostLiftingStatus(SortingStateMachine_t* sm);
static void AbortRivalDeferredStateOnLower(SortingStateMachine_t* sm);
static void CheckRivalResumeReadyTimeout(SortingStateMachine_t* sm);
static uint8_t IsXYAxisReadyForResetConfirm(MotorAxis_t axis);
static uint8_t IsZAxisReadyForResetConfirm(void);
static uint8_t TryManualConfirmReset(SortingStateMachine_t* sm);
static uint8_t ShouldSuppressRepeatedFaultReport(SystemState_t previous_sys_state,
                                                 ErrorCode_t previous_error,
                                                 uint8_t previous_domain,
                                                 uint8_t previous_code,
                                                 uint8_t previous_axis,
                                                 ErrorCode_t error,
                                                 uint8_t detail_domain,
                                                 uint8_t detail_code,
                                                 uint8_t detail_axis);
static uint8_t ProcessResetSafeRaise(SortingStateMachine_t* sm);
static void VacuumOn(void);
static void VacuumOff(void);
static void SendZoneCompensationCommand(uint8_t zone_id, uint16_t distance_mm);
static uint8_t IsManualAdjustSceneClear(const SortingStateMachine_t* sm);
static void ForceManualAdjustSafeState(SortingStateMachine_t* sm);
static uint8_t CheckStateTimeout(SortingStateMachine_t* sm);
static void FinishFormalHoming(SortingStateMachine_t* sm);
static AckResultCode_t RequestVerticalAdjust(SortingStateMachine_t* sm, float protocol_delta_mm);
static AckResultCode_t RequestAxisAdjust(SortingStateMachine_t* sm, MotorAxis_t axis, float delta_mm);
static AckResultCode_t RequestZoneLiftAdjust(SortingStateMachine_t* sm,
                                             uint8_t zone_id,
                                             uint8_t direction,
                                             float distance_mm);
static void ProcessVerticalAdjust(SortingStateMachine_t* sm);
static void ProcessAxisAdjust(SortingStateMachine_t* sm);
static uint8_t HasCapturedPayload(const SortingStateMachine_t* sm);
static uint8_t ZEstopShouldSkipMotorResume(const SortingStateMachine_t* sm);
static uint8_t PickupCanRetrackAfterEstop(const SortingStateMachine_t* sm);
static uint8_t TrackMoveInFlightCanRetrackAfterEstop(const SortingStateMachine_t* sm);
static uint8_t TrackWindowCanRetrackAfterEstop(const SortingStateMachine_t* sm);
static uint8_t ShouldPreserveZoneFullPauseContextOnEstop(const SortingStateMachine_t* sm);
static uint8_t PlaceDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm);
static uint8_t GetFoamDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm);
static uint8_t CoverDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm);
static uint8_t RequeueCurrentSampleForRetrack(SortingStateMachine_t* sm, uint32_t now_tick);
static uint8_t ProcessEstopResumeSafeRaise(SortingStateMachine_t* sm);
static void AdvanceTrackedSamples(SortingStateMachine_t* sm, uint32_t now_tick);
static void ApplyPendingConveyorSpeedUpdate(SortingStateMachine_t* sm, uint32_t now_tick);
static void UpdateTrackTimeout(SortingStateMachine_t* sm, uint32_t eta_ms);
static uint8_t SyncCurrentSampleBackToQueue(SortingStateMachine_t* sm);
static uint8_t TryReplanTrack(SortingStateMachine_t* sm,
                              float current_x,
                              float current_y,
                              uint32_t now_tick);
static uint8_t XYRefInputIsActive(MotorAxis_t axis);
static uint8_t XYRefInputIsStable(MotorAxis_t axis);
static uint16_t XYRefSearchRpm(MotorAxis_t axis);
static uint16_t XYRefDefaultRpm(MotorAxis_t axis);
static void XYRefRestoreDefaultSpeeds(void);
static float XYRefExtendBudgetMm(MotorAxis_t axis);
static uint32_t* XYRefSoftHomeSettleTickPtr(SortingStateMachine_t* sm, MotorAxis_t axis);
static uint8_t XYRefStartFormalHomeAxis(SortingStateMachine_t* sm, MotorAxis_t axis);
static uint8_t XYRefAdvanceFormalHomeAxis(SortingStateMachine_t* sm, MotorAxis_t axis);
static uint8_t XYRefFormalHomeCompleted(const SortingStateMachine_t* sm);
static void XYRefNoteProcessedSample(SortingStateMachine_t* sm);
static void XYRefFinalizeSuccess(SortingStateMachine_t* sm, TickType_t now_tick);
static uint8_t XYRefShouldStartAutoMaint(const SortingStateMachine_t* sm, TickType_t now_tick);
static uint8_t XYRefStartAutoMaint(SortingStateMachine_t* sm);
static void XYRefAbortAutoMaint(SortingStateMachine_t* sm, uint8_t abort_reason);

/** @brief TRACK步骤：计算拦截点并启动XY移动 */
#define TRACK_STEP_PLAN_AND_MOVE  0U
/** @brief TRACK步骤：XY到位后等待样品进入下压窗口 */
#define TRACK_STEP_WAIT_SAMPLE    1U

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化分拣状态机
  */
void SortingStateMachine_Init(SortingStateMachine_t* sm, UART_HandleTypeDef* huart) {
    if (sm == NULL) {
        return;
    }

    /* 清零结构体 */
    memset(sm, 0, sizeof(SortingStateMachine_t));

    /* 初始化子模块 */
    SampleQueue_Init(&sm->sample_queue);
    DynamicZonePlanner_Init();  /* 动态区域规划（替代固定区域） */
    Intercept_Init();
    Production_Motor_Init();
    VacuumOff();

    /* 设置串口句柄 */
    sm->huart = huart;

    /* 初始化状态 */
    sm->sys_state = SYS_STATE_STANDBY;
    sm->work_state = WORK_STATE_IDLE;
    sm->state_enter_time = osKernelGetTickCount();

    /* 初始化标志 */
    sm->pause_pending = 0;
    sm->pause_context_reason = PAUSE_CONTEXT_NONE;
    sm->pause_context_zone_id = 0U;
    sm->estop_deferred_pause_pending = 0;
    sm->reset_pending = 0;
    sm->reset_retry_requires_manual_confirm = 0;
    sm->pause_context_sample_timestamp = 0U;
    sm->pause_context_sample_sequence = 0U;
    sm->sensor_triggered_motor_id = 0;
    sm->homing_complete_delay_start_tick = 0U;
    sm->rival_resume_gate_pending = 0U;
    sm->rival_resume_ready_received = 0U;
    sm->rival_resume_start_accepted = 0U;
    sm->rival_resume_gate_motor_id = 0U;
    sm->rival_resume_expected_motor_id = 0U;
    sm->rival_resume_wait_start_tick = 0U;
    sm->vertical_adjust_pending = 0;
    sm->vertical_adjust_step = 0;
    sm->vertical_adjust_motor_delta_mm = 0.0f;
    sm->vertical_adjust_start_tick = 0U;
    sm->axis_adjust_pending = 0;
    sm->axis_adjust_step = 0;
    sm->axis_adjust_axis = MOTOR_AXIS_X;
    sm->axis_adjust_delta_mm = 0.0f;
    sm->axis_adjust_start_tick = 0U;
    sm->xy_ref_active = 0;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->xy_ref_x_state = XY_REF_AXIS_IDLE;
    sm->xy_ref_y_state = XY_REF_AXIS_IDLE;
    sm->xy_ref_x_need_recalib = 0;
    sm->xy_ref_y_need_recalib = 0;
    sm->xy_ref_x_refine_from_positive = 1U;
    sm->xy_ref_y_refine_from_positive = 1U;
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;
    sm->xy_ref_last_success_tick = 0;
    sm->xy_ref_processed_count_since_last_success = 0;
    sm->xy_ref_idle_armed_tick = 0;
    sm->xy_ref_pending_abort_reason = 0;
    sm->xy_ref_last_diag_reason = XY_REF_DIAG_NONE;
    sm->xy_ref_last_diag_axis = MOTOR_AXIS_MAX;
    sm->xy_ref_last_diag_tick = 0U;
    sm->formal_homing_restart_required = 0;
    sm->reset_safe_raise_pending = 0;
    sm->reset_safe_raise_step = 0;
    sm->estop_resume_safe_raise_pending = 0;
    sm->estop_resume_safe_raise_step = 0;
    sm->estop_restart_place_pending = 0;
    sm->estop_restart_getfoam_pending = 0;
    sm->estop_restart_cover_pending = 0;
    sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
    sm->z_ref_last_fault_tick = 0U;
    sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_NONE;
    sm->fault_detail_code = 0U;
    sm->fault_detail_axis = 0xFFU;
    sm->pending_conveyor_speed_mm_s = 0.0f;
    sm->conveyor_speed_update_pending = 0;
    sm->track_replan_pending = 0;
    sm->track_last_plan_tick_ms = 0;

    /* 初始化测距回零相关变量 */
    sm->homing_sensor_read_step = 0U;
    sm->homing_calculated_distance = 0.0f;
    sm->homing_sensor_start_tick = 0U;

#if AUTO_HOMING_ON_BOOT
    /* 启动后统一先走一次回零流程，再进入待机 */
    sm->sys_state = SYS_STATE_HOMING;
#else
    /* 裸板调试：跳过自动回零，上电直接进待机（坐标为软件记账值，未经机械原点校准） */
    sm->sys_state = SYS_STATE_STANDBY;
#endif
}

/**
  * @brief  挂起“当前样品完成后跳过珍珠棉流程”的暂停上下文
  * @note   这里只给“当前正在处理的样品、且所在样品区刚好就是触发满框的 zone”
  *         发许可证，避免别的区域乱报/抖动把上下文串脏。
  */
void SortingStateMachine_ArmZoneFullPauseContext(SortingStateMachine_t* sm, uint8_t zone_id) {
    if (sm == NULL) {
        return;
    }

    if (!sm->has_current_sample ||
        sm->current_sample.zone_id != zone_id ||
        (sm->work_state != WORK_STATE_PLACE &&
         sm->work_state != WORK_STATE_GETFOAM)) {
        return;
    }

    sm->pause_context_reason = PAUSE_CONTEXT_ZONE_FULL_SKIP_FOAM;
    sm->pause_context_zone_id = zone_id;
    sm->pause_context_sample_timestamp = sm->current_sample_timestamp;
    sm->pause_context_sample_sequence = sm->current_sample_sequence;
}

static void ClearRivalResumeGate(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->rival_resume_gate_pending = 0U;
    sm->rival_resume_ready_received = 0U;
    sm->rival_resume_start_accepted = 0U;
    sm->rival_resume_gate_motor_id = 0U;
    sm->rival_resume_expected_motor_id = 0U;
    sm->rival_resume_wait_start_tick = 0U;
}

static uint8_t IsRivalResumeBusyTransition(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0U;
    }

    return (sm->rival_resume_gate_pending != 0U &&
            sm->rival_resume_start_accepted != 0U &&
            sm->rival_resume_ready_received == 0U &&
            sm->sys_state == SYS_STATE_PAUSE) ? 1U : 0U;
}

static void NotifyHostLiftingStatus(SortingStateMachine_t* sm) {
    if (sm == NULL || sm->huart == NULL) {
        return;
    }

    Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
}

static void AbortRivalDeferredStateOnLower(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    if (sm->rival_resume_gate_pending == 0U || sm->rival_resume_start_accepted != 0U) {
        return;
    }

#if ENABLE_RIVAL_LINK
    (void)RivalProtocol_SendAbortDeferred(RIVAL_LINK_UART);
#endif
}

static void CheckRivalResumeReadyTimeout(SortingStateMachine_t* sm) {
    uint32_t elapsed;

    if (sm == NULL) {
        return;
    }

    if (sm->sys_state != SYS_STATE_PAUSE ||
        sm->rival_resume_gate_pending == 0U ||
        sm->rival_resume_start_accepted == 0U ||
        sm->rival_resume_ready_received != 0U ||
        sm->rival_resume_wait_start_tick == 0U) {
        return;
    }

    elapsed = osKernelGetTickCount() - sm->rival_resume_wait_start_tick;
    if (elapsed < RIVAL_RESUME_READY_TIMEOUT_MS) {
        return;
    }

#if ENABLE_RIVAL_LINK
    (void)RivalProtocol_SendAbortDeferred(RIVAL_LINK_UART);
#endif
    ClearRivalResumeGate(sm);
    EnterLatchedFault(sm, ERROR_RIVAL_READY_TIMEOUT);
}

/*
 * ============================= 样品/上下文清理辅助 =========================
 *
 * 这一组函数不直接推进生产动作，主要负责“收账”和“清现场”：
 * - 从队列里删哪颗样品
 * - 当前样品上下文什么时候清掉
 * - pause 上下文什么时候保留、什么时候作废
 * - 正常完成 / 放弃样品 / 进入故障时统一补哪些副作用
 *
 * 主流程里很多状态跳转看着分散，实际上最终都尽量收敛到这里。
 * ========================================================================
 */

/**
  * @brief  清理队列中的过期样品（内部辅助函数）
  * @note   统一的队列清理逻辑，避免代码重复
  * @note   在所有系统状态下都需要调用此函数（传送带持续运动）
  */
static void CleanupExpiredSamples(SortingStateMachine_t* sm) {
    SampleData_t removed_samples[SAMPLE_QUEUE_SIZE];
    uint8_t removed_count;

    if (sm == NULL) {
        return;
    }

    removed_count = SampleQueue_RemoveExpiredDetailed(&sm->sample_queue,
                                                      Intercept_GetConveyorSpeed(),
                                                      osKernelGetTickCount(),
                                                      removed_samples,
                                                      SAMPLE_QUEUE_SIZE);

    for (uint8_t i = 0; i < removed_count; i++) {
        /*
         * 只为待处理队列中的过期样品补发失败通知。
         * 当前正在处理的样品仍由原有 TRACK/超时路径负责上报，避免重复统计。
         */
        if (removed_samples[i].status != SAMPLE_STATUS_PENDING) {
            continue;
        }

        if (removed_samples[i].zone_id >= 1 && removed_samples[i].zone_id <= 6) {
            Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
        }
    }
}

/**
  * @brief  重置工作状态的步骤计数器
  * @note   这里只清“子状态步进”，不改 sys_state/work_state/当前样品语义。
  *         这样异常恢复、回队列重追、正常完成这几条链都能复用它，而不会顺手把别的上下文抹掉。
  */
static void ResetWorkSteps(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->homing_step = 0;
    sm->track_step = 0;
    sm->pickup_step = 0;
    sm->place_step = 0;
    sm->getfoam_step = 0;
    sm->cover_step = 0;
    sm->move_step = 0;
    sm->homing_complete_delay_start_tick = 0U;
}

static void FinishFormalHoming(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    /* 这里是正式HOMING的统一收尾口。
     * 之所以单独抽函数，是因为：
     * 1. 无 sensor 触发时，Z到位后可直接收尾
     * 2. 有 sensor 触发时，要先经过 200ms 非阻塞延后，再走同一套收尾
     * 这样能保证 0x78 / 0xBB / PAUSE-STANDBY 切换始终只有一个出口，后续维护不容易漏改。 */
    /* 回零收口统一恢复 XY 生产速度，防止角落搜索的低速残留到正常运动 */
    XYRefRestoreDefaultSpeeds();

    sm->homing_step = 0U;
    sm->homing_sensor_read_step = 0U;
    sm->homing_calculated_distance = 0.0f;
    sm->homing_sensor_start_tick = 0U;
    sm->homing_complete_delay_start_tick = 0U;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
    sm->z_ref_last_fault_tick = 0U;
    sm->homed = 1U;
    ClearFaultDetailSnapshot(sm);
    ClearPauseContext(sm);

    if (sm->sensor_triggered_motor_id != 0U) {
        sm->rival_resume_expected_motor_id = sm->sensor_triggered_motor_id;
#if ENABLE_RIVAL_LINK
        RivalProtocol_SendHomingComplete(RIVAL_LINK_UART, sm->sensor_triggered_motor_id);
#endif
        sm->sensor_triggered_motor_id = 0U;
    } else {
        sm->rival_resume_expected_motor_id = 0U;
    }

    if (sm->pause_pending) {
        sm->pause_pending = 0U;
        sm->sys_state = SYS_STATE_PAUSE;
        Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
    } else if (sm->reset_pending) {
        sm->reset_pending = 0U;
        sm->sys_state = SYS_STATE_PAUSE;
        ClearResetRetryConfirmFlag(sm);
        Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
    } else {
        sm->sys_state = SYS_STATE_STANDBY;
    }
}

void SortingStateMachine_HandleRivalDeferredState(SortingStateMachine_t* sm,
                                                  uint8_t phase,
                                                  uint8_t motor_id) {
    if (sm == NULL) {
        return;
    }

    if (motor_id < 1U || motor_id > ZONE_TOTAL_COUNT) {
        return;
    }

    if (phase == RIVAL_DEFERRED_PHASE_HAS_SAMPLE) {
        if (sm->sys_state != SYS_STATE_HOMING && sm->sys_state != SYS_STATE_PAUSE) {
            return;
        }

        if (sm->rival_resume_expected_motor_id == 0U ||
            sm->rival_resume_expected_motor_id != motor_id) {
            return;
        }

        if (sm->rival_resume_gate_pending != 0U) {
            if (sm->rival_resume_gate_motor_id == motor_id) {
                return;
            }
            return;
        }

        sm->rival_resume_gate_pending = 1U;
        sm->rival_resume_ready_received = 0U;
        sm->rival_resume_start_accepted = 0U;
        sm->rival_resume_gate_motor_id = motor_id;
        return;
    }

    if (phase == RIVAL_DEFERRED_PHASE_READY_TO_RUN) {
        if (sm->rival_resume_gate_pending == 0U ||
            sm->rival_resume_gate_motor_id != motor_id) {
            return;
        }

        sm->rival_resume_ready_received = 1U;

        if (sm->rival_resume_start_accepted != 0U &&
            sm->sys_state == SYS_STATE_PAUSE) {
            ClearRivalResumeGate(sm);
            sm->sys_state = SYS_STATE_RUNNING;
            Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
        }
    }
}

/**
  * @brief  从队列中移除当前正在处理的样品
  * @retval 1=已找到并移除, 0=未找到
  * @note   zone_id 先默认取 current_sample，再尽量从队列槽位快照覆盖，
  *         这样即便运行态镜像和队列项出现轻微脱节，完成/失败通知也优先以队列真值为准。
  */
static uint8_t RemoveCurrentSampleFromQueue(SortingStateMachine_t* sm, uint8_t* zone_id) {
    uint8_t index;

    if (sm == NULL) {
        return 0;
    }

    if (zone_id != NULL) {
        *zone_id = sm->current_sample.zone_id;
    }

    index = SampleQueue_FindByIdentifier(&sm->sample_queue,
                                         sm->current_sample_timestamp,
                                         sm->current_sample_sequence);
    if (index == 0xFF) {
        return 0;
    }

    if (zone_id != NULL) {
        SampleData_t sample_snapshot;
        if (SampleQueue_PeekAt(&sm->sample_queue, index, &sample_snapshot) == 0) {
            *zone_id = sample_snapshot.zone_id;
        }
    }

    SampleQueue_RemoveAt(&sm->sample_queue, index);
    return 1;
}

/**
  * @brief  清理当前样品上下文
  */
static void ClearCurrentSampleContext(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->has_current_sample = 0;
    sm->current_sample_timestamp = 0;
    sm->current_sample_sequence = 0;
    sm->estop_restart_place_pending = 0U;
    sm->estop_restart_getfoam_pending = 0U;
    sm->estop_restart_cover_pending = 0U;
    sm->track_timeout_ms = 0;
    sm->track_replan_pending = 0;
    sm->track_last_plan_tick_ms = 0;
    ClearPauseContext(sm);
}

/**
  * @brief  清掉 Pause 的细分上下文
  * @note   和 pause_pending 不同，这里只清“为什么停、停的是哪颗样品”这层语义，
  *         不代表一定取消 Pause 本身。
  */
static void ClearPauseContext(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->pause_context_reason = PAUSE_CONTEXT_NONE;
    sm->pause_context_zone_id = 0U;
    sm->pause_context_sample_timestamp = 0U;
    sm->pause_context_sample_sequence = 0U;
}

/**
  * @brief  判断当前是否应因样品区满框而跳过珍珠棉流程
  * @note   只允许“当前样品区满框 + 已挂起暂停 + 尚未吸住珍珠棉”的收口特例，
   *         避免把人工暂停、珍珠棉区触发或其他区域事件误判成提前完成。
   *         这里必须同时校验：
   *         1. 当前样品仍是当初那一颗（timestamp/sequence 一致）
   *         2. zone_id 仍是当初触发满框的那一个
   *         3. 当前还没吸住珍珠棉（vacuum_on=0）
   *         否则就宁可不跳，也别把后续流程短路错了。
  */
static uint8_t ShouldSkipFoamFlowOnZoneFull(const SortingStateMachine_t* sm) {
    if (sm == NULL || !sm->has_current_sample) {
        return 0U;
    }

    if (sm->pause_pending == 0U || sm->vacuum_on != 0U) {
        return 0U;
    }

    /* zone_id 现在是物料种类标识，无需验证区域有效性 */

    if (sm->pause_context_reason != PAUSE_CONTEXT_ZONE_FULL_SKIP_FOAM ||
        sm->pause_context_zone_id != sm->target_zone_id ||
        sm->pause_context_sample_timestamp != sm->current_sample_timestamp ||
        sm->pause_context_sample_sequence != sm->current_sample_sequence ||
        sm->current_sample.zone_id != sm->target_zone_id) {
        return 0U;
    }

    return 1U;
}

/**
  * @brief  判断是否需要在ESTOP后补回“完成当前样品后暂停”的意图
  * @note   只覆盖吸附/搬运收尾链路，避免污染 TRACK/IDLE/HOMING/RESET 语义
  */
static uint8_t ShouldLatchDeferredPauseOnEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->sys_state != SYS_STATE_RUNNING ||
        sm->pause_pending == 0U) {
        return 0U;
    }

    switch (sm->work_state) {
        case WORK_STATE_PICKUP:
        case WORK_STATE_MOVE:
        case WORK_STATE_PLACE:
        case WORK_STATE_GETFOAM:
        case WORK_STATE_COVER:
            return 1U;

        default:
            return 0U;
    }
}

/**
  * @brief  判断当前是否已吸住载荷
  * @note   用物理事实收口ESTOP恢复语义：vacuum_on=1 视为应保留现场
  */
static uint8_t HasCapturedPayload(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0;
    }

    return (sm->vacuum_on != 0U) ? 1U : 0U;
}

/**
  * @brief  判断ESTOP后当前Z状态是否禁止按普通剩余位移续跑
  * @note   覆盖文档8.5的场景A/B：命中已确认待收口、或停在下点稳定窗口
  */
static uint8_t ZEstopShouldSkipMotorResume(const SortingStateMachine_t* sm) {
    uint8_t z_hit_confirmed;

    if (sm == NULL) {
        return 0U;
    }

    z_hit_confirmed = (!Production_Motor_IsZReferenceActive() &&
                       Production_Motor_IsReached(MOTOR_AXIS_Z)) ? 1U : 0U;

    switch (sm->work_state) {
        case WORK_STATE_PICKUP:
            return ((sm->pickup_step == 2U && z_hit_confirmed) ||
                    (sm->pickup_step == 3U) ||
                    (sm->pickup_step == 5U && z_hit_confirmed)) ? 1U : 0U;

        case WORK_STATE_PLACE:
            return ((sm->place_step == 2U && z_hit_confirmed) ||
                    (sm->place_step == 3U) ||
                    (sm->place_step == 5U && z_hit_confirmed)) ? 1U : 0U;

        case WORK_STATE_GETFOAM:
            return ((sm->getfoam_step == 4U && z_hit_confirmed) ||
                    (sm->getfoam_step == 5U) ||
                    (sm->getfoam_step == 7U && z_hit_confirmed)) ? 1U : 0U;

        case WORK_STATE_COVER:
            return ((sm->cover_step == 4U && z_hit_confirmed) ||
                    (sm->cover_step == 5U) ||
                    (sm->cover_step == 7U && z_hit_confirmed)) ? 1U : 0U;

        default:
            return 0U;
    }
}

/**
  * @brief  判断PICKUP急停时是否仍可按“未吸住样品，回队列重追”处理
  * @note   若下参考点已命中并待进入专用收口，则必须保留现场，不能误回滚为重追
  */
static uint8_t PickupCanRetrackAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL || sm->work_state != WORK_STATE_PICKUP || HasCapturedPayload(sm)) {
        return 0U;
    }

    if (sm->pickup_step != 2U) {
        return 1U;
    }

    if (Production_Motor_IsZReferenceActive()) {
        return 1U;
    }

    return Production_Motor_IsReached(MOTOR_AXIS_Z) ? 0U : 1U;
}

/**
  * @brief  判断TRACK去拦截点途中是否可在ESTOP后回队列重追
   * @note   这里覆盖的是“旧拦截计划已经发给 XY，但机械手还没真正到位”的半路中断。
   *         当前实现里 TRACK_STEP_PLAN_AND_MOVE 很快就会切到 WAIT_SAMPLE，
   *         所以真正现场大多数“去拦截点路上被急停”的时刻，看到的其实是
   *         WAIT_SAMPLE + XY 未到位。这里把这两种状态统一收口为“回队列重追”，
   *         不再硬续旧拦截计划。
  */
static uint8_t TrackMoveInFlightCanRetrackAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->work_state != WORK_STATE_TRACK ||
        !sm->has_current_sample ||
        HasCapturedPayload(sm)) {
        return 0U;
    }

    if (sm->track_step != TRACK_STEP_PLAN_AND_MOVE &&
        sm->track_step != TRACK_STEP_WAIT_SAMPLE) {
        return 0U;
    }

    return Production_Motor_WaitMultiAxis(MOTOR_DONE_XY) ? 0U : 1U;
}

/**
  * @brief  判断TRACK等窗场景是否可在ESTOP后回队列重追
   * @note   这和 TrackMoveInFlightCanRetrackAfterEstop() 的区别在于：
   *         这里只处理“XY 已经真的到拦截点，当前纯粹是在等样品进窗口”的场景。
   *         一旦 XY 已到位而 Z 还没开始，恢复后继续等旧窗口没有意义，
   *         直接回队列重追更稳。
  */
static uint8_t TrackWindowCanRetrackAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->work_state != WORK_STATE_TRACK ||
        sm->track_step != TRACK_STEP_WAIT_SAMPLE ||
        !sm->has_current_sample ||
        HasCapturedPayload(sm)) {
        return 0U;
    }

    return Production_Motor_WaitMultiAxis(MOTOR_DONE_XY) ? 1U : 0U;
}

/**
  * @brief  判断ESTOP时是否要保留“满框后跳过珍珠棉”的 Pause 上下文
  * @note   只有当 pause_pending 已经挂起、上下文绑定的就是当前这颗样品，
  *         才允许跨 ESTOP 保留；否则统一清掉，避免陈年上下文污染下一轮流程。
  */
static uint8_t ShouldPreserveZoneFullPauseContextOnEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->pause_pending == 0U ||
        sm->pause_context_reason != PAUSE_CONTEXT_ZONE_FULL_SKIP_FOAM ||
        !sm->has_current_sample) {
        return 0U;
    }

    /* zone_id 现在是物料种类标识，无需验证区域有效性 */

    return (sm->pause_context_zone_id == sm->current_sample.zone_id &&
            sm->pause_context_sample_timestamp == sm->current_sample_timestamp &&
            sm->pause_context_sample_sequence == sm->current_sample_sequence) ? 1U : 0U;
}

/**
  * @brief  判断PLACE下压中途被ESTOP打断后是否必须回上参考并重启放样
   * @note   只收口“已吸住样品且 Z 正在下参考搜索”的半路中断，避免误伤未下压场景。
   *         一旦命中这条语义，恢复后绝不能按普通剩余位移继续向下，
   *         而是要先回上参考，再把本次 PLACE 从头重启。
  */
static uint8_t PlaceDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->estop_resume_safe_raise_pending != 0U ||
        sm->work_state != WORK_STATE_PLACE ||
        sm->place_step != 2U ||
        sm->vacuum_on == 0U) {
        return 0U;
    }

    return Production_Motor_IsZReferenceActive() ? 1U : 0U;
}

/**
  * @brief  判断GETFOAM下压取膜阶段被ESTOP打断后是否必须回上参考并重启取膜
   * @note   收口“珍珠棉区已到位、Z 正在准备/下压、且真空尚未开启”的中断窗口。
   *         GETFOAM step2 已经进入 Z 准备窗口，step3 已经进入下参考搜索；
   *         两者在恢复语义上都不能按普通剩余位移继续向下，而是要先回上参考，
   *         再从 GETFOAM 的下压准备阶段重新开始。
  */
static uint8_t GetFoamDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->estop_resume_safe_raise_pending != 0U ||
        sm->work_state != WORK_STATE_GETFOAM ||
        sm->vacuum_on != 0U) {
        return 0U;
    }

    return (sm->getfoam_step == 2U || sm->getfoam_step == 9U || sm->getfoam_step == 3U || sm->getfoam_step == 4U) ? 1U : 0U;
}

/**
  * @brief  判断COVER下压中途被ESTOP打断后是否必须回上参考并重启覆盖下压
   * @note   只收口“珍珠棉仍吸在夹具上、Z 正在向样品区下参考搜索”的半路中断。
   *         一旦命中这条语义，恢复后绝不能按普通剩余位移继续向下，
   *         而是要先回上参考，再把本次 COVER 的下压步骤重新开始。
  */
static uint8_t CoverDownstrokeShouldRestartAfterEstop(const SortingStateMachine_t* sm) {
    if (sm == NULL ||
        sm->work_state != WORK_STATE_COVER ||
        sm->cover_step != 3U ||
        sm->vacuum_on == 0U ||
        sm->estop_resume_safe_raise_pending != 0U) {
        return 0U;
    }

    return Production_Motor_IsZReferenceActive() ? 1U : 0U;
}

/**
  * @brief  放弃当前样品并继续运行
  */
static void AbortCurrentSample(SortingStateMachine_t* sm, ErrorCode_t error, uint8_t complete_reason) {
    uint8_t zone_id = 0;

    if (sm == NULL) {
        return;
    }

    sm->last_error = error;

    /* TRACK阶段的失败只影响当前样品，停止残余运动后继续处理下一颗 */
    Production_Motor_EmergencyStop();
    Production_Motor_ClearResume();

    if (sm->vacuum_on) {
        VacuumOff();
        sm->vacuum_on = 0;
    }

    RemoveCurrentSampleFromQueue(sm, &zone_id);
    ResetWorkSteps(sm);
    ClearCurrentSampleContext(sm);

    if (zone_id >= 1 && zone_id <= 6) {
        Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
    }

    XYRefNoteProcessedSample(sm);
    EnterState(sm, WORK_STATE_IDLE);
}

/**
  * @brief  进入锁定型故障，等待上位机复位后回零
  */
static void EnterLatchedFault(SortingStateMachine_t* sm, ErrorCode_t error) {
    SystemState_t previous_sys_state;
    ErrorCode_t previous_error;
    uint8_t previous_domain;
    uint8_t previous_code;
    uint8_t previous_axis;
    uint8_t detail_domain = FAULT_DETAIL_DOMAIN_NONE;
    uint8_t detail_code = 0U;
    uint8_t detail_axis = 0xFFU;
    uint8_t suppress_report;

    if (sm == NULL) {
        return;
    }

    sm->homed = 0U;
    previous_sys_state = sm->sys_state;
    previous_error = sm->last_error;
    previous_domain = sm->fault_detail_domain;
    previous_code = sm->fault_detail_code;
    previous_axis = sm->fault_detail_axis;
    AbortRivalDeferredStateOnLower(sm);
    ClearRivalResumeGate(sm);

    if (previous_sys_state != SYS_STATE_ERROR) {
        ClearResetRetryConfirmFlag(sm);
    }
    if (sm->reset_pending) {
        sm->reset_retry_requires_manual_confirm = 1U;
    }

    sm->last_error = error;
    if (error == ERROR_POSITION_INVALID) {
        sm->z_ref_last_fault_reason = (uint8_t)Production_Motor_GetZReferenceFaultReason();
        sm->z_ref_last_fault_tick = osKernelGetTickCount();
    } else {
        sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
        sm->z_ref_last_fault_tick = 0U;
    }
    CaptureFaultDetailSnapshot(sm, error);
    BuildFaultDetail(sm, error, &detail_domain, &detail_code, &detail_axis);
    suppress_report = ShouldSuppressRepeatedFaultReport(previous_sys_state,
                                                       previous_error,
                                                       previous_domain,
                                                       previous_code,
                                                       previous_axis,
                                                       error,
                                                       detail_domain,
                                                       detail_code,
                                                       detail_axis);
    sm->sys_state = SYS_STATE_ERROR;

    Production_Motor_EmergencyStop();
    Production_Motor_ClearResume();
    (void)Production_Motor_CancelXYReferenceSearch(MOTOR_AXIS_X);
    (void)Production_Motor_CancelXYReferenceSearch(MOTOR_AXIS_Y);
    (void)Production_Motor_CancelZReferenceSearch();
    XYRefRestoreDefaultSpeeds();

    /* 无吸附载荷时强制关阀；有载荷时保持现场，交给人工检查后复位 */
    if (!sm->vacuum_on) {
        VacuumOff();
        sm->vacuum_on = 0;
    }

    sm->pause_pending = 0;
    sm->estop_deferred_pause_pending = 0;
    sm->reset_pending = 0;
    sm->vertical_adjust_pending = 0;
    sm->vertical_adjust_step = 0;
    sm->vertical_adjust_motor_delta_mm = 0.0f;
    sm->vertical_adjust_start_tick = 0U;
    sm->axis_adjust_pending = 0;
    sm->axis_adjust_step = 0;
    sm->axis_adjust_axis = MOTOR_AXIS_X;
    sm->axis_adjust_delta_mm = 0.0f;
    sm->axis_adjust_start_tick = 0U;
    sm->xy_ref_active = 0;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->xy_ref_x_state = XY_REF_AXIS_FAULT;
    sm->xy_ref_y_state = XY_REF_AXIS_FAULT;
    sm->xy_ref_processed_count_since_last_success = 0;
    sm->xy_ref_idle_armed_tick = 0;
    sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
    sm->xy_ref_x_refine_from_positive = 1U;
    sm->xy_ref_y_refine_from_positive = 1U;
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;
    sm->sensor_triggered_motor_id = 0U;
    sm->homing_complete_delay_start_tick = 0U;
    sm->formal_homing_restart_required = 0;
    sm->reset_safe_raise_pending = 0;
    sm->reset_safe_raise_step = 0;
    sm->estop_resume_safe_raise_pending = 0;
    sm->estop_resume_safe_raise_step = 0;
    sm->estop_restart_place_pending = 0;
    sm->estop_restart_getfoam_pending = 0;
    sm->estop_restart_cover_pending = 0;
    ClearPauseContext(sm);

    if (!suppress_report) {
        Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, (uint16_t)error);
    }
}

static void ClearFaultDetailSnapshot(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_NONE;
    sm->fault_detail_code = 0U;
    sm->fault_detail_axis = 0xFFU;
}

static void CaptureFaultDetailSnapshot(SortingStateMachine_t* sm, ErrorCode_t error) {
    if (sm == NULL) {
        return;
    }

    ClearFaultDetailSnapshot(sm);

    if (error != ERROR_POSITION_INVALID) {
        return;
    }

    if (sm->xy_ref_last_diag_reason == XY_REF_DIAG_RESET_CONFIRM_NOT_READY) {
        sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_XY_REF;
        sm->fault_detail_code = sm->xy_ref_last_diag_reason;
        sm->fault_detail_axis = (sm->xy_ref_last_diag_axis < MOTOR_AXIS_MAX) ?
                                sm->xy_ref_last_diag_axis :
                                0xFFU;
        return;
    }

    if (sm->xy_ref_active &&
        sm->xy_ref_last_diag_reason != XY_REF_DIAG_NONE) {
        sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_XY_REF;
        sm->fault_detail_code = sm->xy_ref_last_diag_reason;
        sm->fault_detail_axis = (sm->xy_ref_last_diag_axis < MOTOR_AXIS_MAX) ?
                                sm->xy_ref_last_diag_axis :
                                0xFFU;
        return;
    }

    if ((Production_Motor_IsZReferenceActive() ||
         sm->z_ref_last_fault_reason != Z_REF_FAULT_NONE)) {
        sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_Z_REF;
        sm->fault_detail_code = sm->z_ref_last_fault_reason;
        sm->fault_detail_axis = (uint8_t)MOTOR_AXIS_Z;
        return;
    }

    sm->fault_detail_domain = FAULT_DETAIL_DOMAIN_GENERIC_POSITION;
}

static void BuildFaultDetail(const SortingStateMachine_t* sm,
                             ErrorCode_t error,
                             uint8_t* detail_domain,
                             uint8_t* detail_code,
                             uint8_t* detail_axis) {
    if (detail_domain == NULL || detail_code == NULL || detail_axis == NULL) {
        return;
    }

    *detail_domain = FAULT_DETAIL_DOMAIN_NONE;
    *detail_code = 0U;
    *detail_axis = 0xFFU;

    if (sm == NULL || error != ERROR_POSITION_INVALID) {
        return;
    }

    *detail_domain = sm->fault_detail_domain;
    *detail_code = sm->fault_detail_code;
    *detail_axis = sm->fault_detail_axis;
}

/**
  * @brief  清掉“复位失败后需人工确认”的挂起标志
  * @note   这是 reset 流程的附加语义，不属于通用 fault/pause 上下文。
  */
static void ClearResetRetryConfirmFlag(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    sm->reset_retry_requires_manual_confirm = 0U;
}

/**
  * @brief  判断当前 reset 是否必须走人工确认收口
  * @note   单独包一层 helper，是为了让调用点表达的是“业务决策”，
  *         而不是直接去读某个裸标志位。
  */
static uint8_t ShouldUseManualConfirmReset(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0U;
    }

    return sm->reset_retry_requires_manual_confirm ? 1U : 0U;
}

/**
  * @brief  判断某个 XY 轴是否满足“可人工确认回零”的条件
  * @note   只有“参考输入稳定 + 软件坐标已在近零容差内”两者同时成立才算 ready。
  *         缺一条都说明这根轴的真值还不够硬，不能靠人工确认硬收口。
  */
static uint8_t IsXYAxisReadyForResetConfirm(MotorAxis_t axis) {
    float current_pos = 0.0f;

    if (axis != MOTOR_AXIS_X && axis != MOTOR_AXIS_Y) {
        return 0U;
    }

    Production_Motor_GetPosition(axis, &current_pos);
    return (XYRefInputIsStable(axis) &&
            fabsf(current_pos) <= XY_REF_NEAR_ZERO_TOLERANCE_MM) ? 1U : 0U;
}

/**
  * @brief  判断 Z 轴是否满足“可人工确认回零”的条件
  * @note   和 XY 一样，必须同时满足物理参考稳定与软件坐标接近上参考真值。
  */
static uint8_t IsZAxisReadyForResetConfirm(void) {
    float current_z = 0.0f;

    Production_Motor_GetPosition(MOTOR_AXIS_Z, &current_z);
    return (Production_Motor_IsZUpperReferenceStable() &&
            fabsf(current_z - Z_REFERENCE_UPPER_MM) <= Z_HOME_NEAR_ZERO_TOLERANCE_MM) ? 1U : 0U;
}

/**
  * @brief  尝试用“当前现场已可信”的口径直接完成一次 reset 收口
  * @retval 0=确认成功并已切回 PAUSE, 1=条件不满足并已转故障
  * @note   这不是重新跑运动，只是当人工确认现场已经停在可信参考位时，
  *         把软件账本重建回来，避免为了最后几毫米反复折腾机构。
  */
static uint8_t TryManualConfirmReset(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1U;
    }

    if (!IsXYAxisReadyForResetConfirm(MOTOR_AXIS_X)) {
        SortingStateMachine_RecordXYReferenceDiag(sm,
                                                  MOTOR_AXIS_X,
                                                  XY_REF_DIAG_RESET_CONFIRM_NOT_READY);
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return 1U;
    }

    if (!IsXYAxisReadyForResetConfirm(MOTOR_AXIS_Y)) {
        SortingStateMachine_RecordXYReferenceDiag(sm,
                                                  MOTOR_AXIS_Y,
                                                  XY_REF_DIAG_RESET_CONFIRM_NOT_READY);
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return 1U;
    }

    if (!IsZAxisReadyForResetConfirm()) {
        Production_Motor_SetZReferenceFaultReason(Z_REF_FAULT_RESET_CONFIRM_NOT_READY);
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return 1U;
    }

    Production_Motor_SetPosition(MOTOR_AXIS_X, 0.0f);
    Production_Motor_ClearResumeAxis(MOTOR_AXIS_X);
    Production_Motor_SetPosition(MOTOR_AXIS_Y, 0.0f);
    Production_Motor_ClearResumeAxis(MOTOR_AXIS_Y);
    (void)Production_Motor_FinalizeZReferencePosition(Z_REFERENCE_UPPER_MM);
    Production_Motor_ClearResume();

    sm->last_error = ERROR_NONE;
    sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
    sm->z_ref_last_fault_tick = 0U;
    ClearFaultDetailSnapshot(sm);
    SortingStateMachine_ClearXYReferenceDiag(sm);
    sm->reset_pending = 0U;
    sm->sys_state = SYS_STATE_PAUSE;
    ClearResetRetryConfirmFlag(sm);
    Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
    return 0U;
}

static uint8_t ShouldSuppressRepeatedFaultReport(SystemState_t previous_sys_state,
                                                 ErrorCode_t previous_error,
                                                 uint8_t previous_domain,
                                                 uint8_t previous_code,
                                                 uint8_t previous_axis,
                                                 ErrorCode_t error,
                                                 uint8_t detail_domain,
                                                 uint8_t detail_code,
                                                 uint8_t detail_axis) {
    if (previous_sys_state != SYS_STATE_ERROR) {
        return 0U;
    }

    return (previous_error == error &&
            previous_domain == detail_domain &&
            previous_code == detail_code &&
            previous_axis == detail_axis) ? 1U : 0U;
}

/*
 * ============================= RESET / ESTOP / 恢复辅助 ====================
 *
 * 这一组函数回答的是“中断之后怎么接”：
 * - 当前样品要不要回队列重追
 * - Z 轴要不要先 safe-raise 再说
 * - RESET 后是完整恢复，还是只做人工确认式 reset
 * - TRACK 里皮带改速后要不要重规划
 *
 * 真正现场最容易翻车的，多半都在这一段边界条件里。
 * ========================================================================
 */

/**
  * @brief  故障/急停复位后，先将Z轴抬到安全高度，再执行标准回零
  * @retval 1=本轮已处理/仍在执行, 0=无需此流程
  * @note   reset safe raise 和 estop safe raise 的区别在于：
  *         它完成后不回原工作流，而是无条件继续走正式 HOMING。
  */
static uint8_t ProcessResetSafeRaise(SortingStateMachine_t* sm) {
    uint8_t z_state;
    Motor_Status_t st;

    if (sm == NULL || !sm->reset_safe_raise_pending) {
        return 0;
    }

    if (sm->reset_safe_raise_step == 0) {
        st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->reset_safe_raise_step = 1;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return 1;
    }

    if (sm->reset_safe_raise_step == 1) {
        if (!Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            return 1;
        }

        /* 按方案要求，RESET/HOMING 前的“安全抬升”必须走上参考点闭环，
         * 不能再按旧软件 Z 坐标盲目估算抬升距离。 */
        if (Production_Motor_MoveZToUpperReferenceFormalCreep() == MOTOR_OK) {
            sm->reset_safe_raise_step = 2;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return 1;
    }

    if (sm->reset_safe_raise_step == 2) {
        ZReferenceProgress_t z_progress = Production_Motor_AdvanceZReferenceMove();
        z_state = (z_progress == Z_REF_PROGRESS_DONE) ? 2U :
                  (z_progress == Z_REF_PROGRESS_FAULT) ? 0U : 1U;
        if (z_state == 0U) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return 1;
        }
        if (z_state == 2U) {
            Production_Motor_FinishVertical(MOTOR_AXIS_Z);
            sm->reset_safe_raise_pending = 0;
            sm->reset_safe_raise_step = 0;
        }
        return 1;
    }

    sm->reset_safe_raise_pending = 0;
    sm->reset_safe_raise_step = 0;
    return 0;
}

/**
  * @brief  将当前样品回退到队列，恢复后重新TRACK
  * @retval 1=回队列成功, 0=队列项缺失，保持上层按保守现场语义处理
   * @note   这条链会同时做三件事：
   *         1. 把当前样品推进到 now_tick 的实时位置
   *         2. 队列状态打回 PENDING
   *         3. 清掉当前 work_state/sample 上下文，让后续统一从 IDLE -> TRACK 重来
   *         所以调用方不需要再手搓第二套“回队列重追”的清理逻辑。
  */
static uint8_t RequeueCurrentSampleForRetrack(SortingStateMachine_t* sm, uint32_t now_tick) {
    uint8_t index;

    if (sm == NULL || !sm->has_current_sample) {
        return 0U;
    }

    Intercept_AdvanceSampleToTime(&sm->current_sample,
                                  Intercept_GetConveyorSpeed(),
                                  now_tick);

    index = SampleQueue_FindByIdentifier(&sm->sample_queue,
                                         sm->current_sample_timestamp,
                                         sm->current_sample_sequence);
    if (index == 0xFF) {
        return 0U;
    }

    (void)SampleQueue_UpdateRealtimePosition(&sm->sample_queue,
                                             index,
                                             sm->current_sample.current_y_mm,
                                             sm->current_sample.last_update_tick_ms);
    (void)SampleQueue_UpdateStatus(&sm->sample_queue, index, SAMPLE_STATUS_PENDING);

    ResetWorkSteps(sm);
    ClearCurrentSampleContext(sm);
    sm->work_state = WORK_STATE_IDLE;
    return 1U;
}

/**
  * @brief  ESTOP恢复运行后，先将Z轴抬到安全高度再重新进入正常流程
   * @retval 1=本轮已处理/仍在执行, 0=无需此流程
   * @note   这条 safe raise 不是普通 Z 上升动作，它的职责是把“ESTOP 时停在半路的 Z”
   *         收回到一个可继续决策的安全真值。当前主要被两类场景复用：
   *         1. PICKUP 未吸住样品后要重追
   *         2. PLACE / GETFOAM / COVER 下压半路被打断后，要先回上参考再重做这次下压
   *         所以这里完成后只负责清 safe raise 本身；后续是回 IDLE 重追，还是重启对应工序，
   *         由挂在状态机里的 pending 决定。
  */
static uint8_t ProcessEstopResumeSafeRaise(SortingStateMachine_t* sm) {
    uint8_t z_state;
    Motor_Status_t st;

    if (sm == NULL || !sm->estop_resume_safe_raise_pending) {
        return 0;
    }

    if (sm->estop_resume_safe_raise_step == 0) {
        st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->estop_resume_safe_raise_step = 1;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return 1;
    }

    if (sm->estop_resume_safe_raise_step == 1) {
        if (!Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            return 1;
        }

        /* ESTOP 恢复运行前同样先回上参考点。
         * 这里的目标不是“恢复到原账本高度”，而是先把 Z 轴收回安全真值，再决定后续流程。 */
        if (Production_Motor_MoveZToUpperReferenceFormalCreep() == MOTOR_OK) {
            sm->estop_resume_safe_raise_step = 2;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return 1;
    }

    if (sm->estop_resume_safe_raise_step == 2) {
        ZReferenceProgress_t z_progress = Production_Motor_AdvanceZReferenceMove();
        z_state = (z_progress == Z_REF_PROGRESS_DONE) ? 2U :
                  (z_progress == Z_REF_PROGRESS_FAULT) ? 0U : 1U;
        if (z_state == 0U) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return 1;
        }
        if (z_state == 2U) {
            Production_Motor_FinishVertical(MOTOR_AXIS_Z);
            sm->estop_resume_safe_raise_pending = 0;
            sm->estop_resume_safe_raise_step = 0;
            if (sm->estop_restart_place_pending &&
                sm->work_state == WORK_STATE_PLACE) {
                sm->place_step = 0U;
                sm->state_enter_time = osKernelGetTickCount();
            }
            if (sm->estop_restart_getfoam_pending &&
                sm->work_state == WORK_STATE_GETFOAM) {
                sm->getfoam_step = 1U;
                sm->state_enter_time = osKernelGetTickCount();
            }
            if (sm->estop_restart_cover_pending &&
                sm->work_state == WORK_STATE_COVER) {
                sm->cover_step = 1U;
                sm->state_enter_time = osKernelGetTickCount();
            }
            sm->estop_restart_place_pending = 0U;
            sm->estop_restart_getfoam_pending = 0U;
            sm->estop_restart_cover_pending = 0U;
        }
        return 1;
    }

    sm->estop_resume_safe_raise_pending = 0;
    sm->estop_resume_safe_raise_step = 0;
    sm->estop_restart_place_pending = 0;
    sm->estop_restart_getfoam_pending = 0;
    sm->estop_restart_cover_pending = 0;
    return 0;
}

/**
  * @brief  推进队列中待处理样品与当前TRACK样品的位置
  * @note   队列账本和 current_sample 运行态镜像必须在同一个 now_tick 口径下推进，
  *         否则重规划、回队列、过期清理这些逻辑就会各拿各的时间快照。
  */
static void AdvanceTrackedSamples(SortingStateMachine_t* sm, uint32_t now_tick) {
    float conveyor_speed;

    if (sm == NULL) {
        return;
    }

    conveyor_speed = Intercept_GetConveyorSpeed();
    SampleQueue_AdvancePendingToNow(&sm->sample_queue, conveyor_speed, now_tick);

    if (sm->has_current_sample && sm->work_state == WORK_STATE_TRACK) {
        Intercept_AdvanceSampleToTime(&sm->current_sample, conveyor_speed, now_tick);
    }
}

/**
  * @brief  在状态机任务上下文内应用待生效的传送带速度
  * @note   换速前先把所有样品推进到 old_speed 下的 now_tick，再切换新速度。
  *         这样能保证速度切换点前后的位移账本连续，不会凭空多走或少走一截。
  */
static void ApplyPendingConveyorSpeedUpdate(SortingStateMachine_t* sm, uint32_t now_tick) {
    float old_speed;
    float new_speed;
    float speed_delta;
    float speed_ratio;

    if (sm == NULL || sm->conveyor_speed_update_pending == 0) {
        return;
    }

    old_speed = Intercept_GetConveyorSpeed();
    new_speed = sm->pending_conveyor_speed_mm_s;

    SampleQueue_AdvancePendingToNow(&sm->sample_queue, old_speed, now_tick);
    if (sm->has_current_sample && sm->work_state == WORK_STATE_TRACK) {
        Intercept_AdvanceSampleToTime(&sm->current_sample, old_speed, now_tick);
    }

    Intercept_SetConveyorSpeed(new_speed);
    sm->conveyor_speed_update_pending = 0;

    speed_delta = fabsf(new_speed - old_speed);
    speed_ratio = (old_speed > 0.0f) ? (speed_delta / old_speed) : 1.0f;
    if (sm->has_current_sample &&
        sm->work_state == WORK_STATE_TRACK &&
        (speed_delta >= TRACK_REPLAN_SPEED_DELTA_MM_S ||
         speed_ratio >= TRACK_REPLAN_SPEED_DELTA_RATIO)) {
        sm->track_replan_pending = 1;
    }
}

/**
  * @brief  更新TRACK动态超时
  * @note   这里的超时不是单纯拿 ETA 当 deadline，而是额外叠加下抓提前量和缓冲。
  *         否则慢皮带或临界重规划场景里，TRACK 很容易还没真正错过窗口就被提前判死。
  */
static void UpdateTrackTimeout(SortingStateMachine_t* sm, uint32_t eta_ms) {
    uint32_t pickup_lead_time_ms;

    if (sm == NULL) {
        return;
    }

    pickup_lead_time_ms = (uint32_t)Intercept_GetZDescentTimeMs();
    sm->track_timeout_ms = eta_ms + pickup_lead_time_ms + 1000U;
    if (sm->track_timeout_ms < TIMEOUT_TRACK_MS) {
        sm->track_timeout_ms = TIMEOUT_TRACK_MS;
    }
}

/*
 * ============================= XY 参考校准子状态机 ==========================
 *
 * XYRef 不是主 work_state 的一部分，它是一条并行的“真值重建链”：
 * - 正式回零时，属于 HOMING 的前半段
 * - 自动维护时，只能在 RUNNING + IDLE + 队列空 的窗口偷偷跑
 *
 * 这里修的不是“去某个位置”，而是“把软件坐标重新钉回物理参考真值”。
 * 读这一段时重点盯住三步：
 * - SOFT_HOME: 先按软件坐标回 0
 * - SOFT_HOME_SETTLE: 给传感器一个静稳观察窗
 * - SLOW_SEARCH: 观察窗还没命中，才进入慢搜补找
 * ========================================================================
 */

static uint8_t XYRefInputIsActive(MotorAxis_t axis) {
    switch (axis) {
        case MOTOR_AXIS_X:
            return XL9555_ReadPin(XL9555_BIT_X_RIGHT);   /* P00 - X轴右限位（回零） */
        case MOTOR_AXIS_Y:
            return XL9555_ReadPin(XL9555_BIT_Y_REF);     /* P02 - Y轴限位（回零） */
        default:
            return 0U;
    }
}

static uint8_t XYRefInputIsStable(MotorAxis_t axis) {
    if (!XYRefInputIsActive(axis)) {
        return 0U;
    }

    osDelay(XY_REF_DEBOUNCE_MS);
    return XYRefInputIsActive(axis);
}

static uint16_t XYRefSearchRpm(MotorAxis_t axis) {
    return (axis == MOTOR_AXIS_X) ? X_REF_SEARCH_RPM : Y_REF_SEARCH_RPM;
}

static uint16_t XYRefDefaultRpm(MotorAxis_t axis) {
    /* 回零后恢复的生产速度 = 按距选速的基准速度（短距原速），
     * 与 Production_Motor_Init / SelectMoveSpeedPolicy 同口径；
     * Y 基准钉在 400（提速前钳位实跑值），不随上限抬高而变 */
    return (axis == MOTOR_AXIS_X) ? MOTOR_PROD_BASE_RPM_X : MOTOR_PROD_BASE_RPM_Y;
}

static void XYRefRestoreDefaultSpeeds(void) {
    Axis_SetSpeed_RPM(AXIS_X, XYRefDefaultRpm(MOTOR_AXIS_X));
    Axis_SetSpeed_RPM(AXIS_Y, XYRefDefaultRpm(MOTOR_AXIS_Y));
    /* 同步清掉按距选速的加减速增强标志，避免残留 2 倍加减速进入后续运动 */
    Axis_SetRampBoost(AXIS_X, 0U);
    Axis_SetRampBoost(AXIS_Y, 0U);
}

static uint32_t* XYRefSoftHomeSettleTickPtr(SortingStateMachine_t* sm, MotorAxis_t axis) {
    if (sm == NULL) {
        return NULL;
    }

    /* 这两个 tick 只服务“软件回零完成后的静稳窗口”。
     * 不单独再造一套 X/Y 分支代码，统一靠 axis 映射到对应字段。 */
    return (axis == MOTOR_AXIS_X) ?
           &sm->xy_ref_x_soft_home_settle_start_tick :
           &sm->xy_ref_y_soft_home_settle_start_tick;
}

static float XYRefExtendBudgetMm(MotorAxis_t axis) {
    return (axis == MOTOR_AXIS_X) ? X_REF_EXTEND_BUDGET_MM : Y_REF_EXTEND_BUDGET_MM;
}

/**
  * @brief  启动某一轴的正式 XY 回零链
  * @retval 1=已成功进入本轴回零流程, 0=启动失败
  * @note   先尝试“起点已在参考附近”的短路成功，其余情况统一进入
  *         soft-home -> 观察窗 -> 必要时慢搜找补 这条链。
  */
static uint8_t XYRefStartFormalHomeAxis(SortingStateMachine_t* sm, MotorAxis_t axis) {
    float current_pos = 0.0f;
    Motor_Status_t st;
    uint8_t* axis_state;
    uint8_t* refine_from_positive;
    uint32_t* settle_start_tick;

    if (sm == NULL) {
        return 0U;
    }

    axis_state = (axis == MOTOR_AXIS_X) ? &sm->xy_ref_x_state : &sm->xy_ref_y_state;
    refine_from_positive = (axis == MOTOR_AXIS_X) ?
                           &sm->xy_ref_x_refine_from_positive :
                           &sm->xy_ref_y_refine_from_positive;
    settle_start_tick = XYRefSoftHomeSettleTickPtr(sm, axis);

    Production_Motor_GetPosition(axis, &current_pos);
    /* 仅“起始已稳定停在参考点附近”这一种短路场景允许在状态机内直接认零；
     * 运动过程中的命中提交统一走 EXTI + Task_SafetyMonitor 事件链。 */
    if (XYRefInputIsStable(axis) && fabsf(current_pos) <= XY_REF_NEAR_ZERO_TOLERANCE_MM) {
        Production_Motor_SetPosition(axis, 0.0f);
        Production_Motor_ClearResumeAxis(axis);
        if (settle_start_tick != NULL) {
            /* 起点直接短路成功时，明确把窗口 tick 清零，
             * 避免上一轮残留值让后面的人调试时看不懂。 */
            *settle_start_tick = 0U;
        }
        *axis_state = XY_REF_AXIS_DONE;
        return 1U;
    }

    /* 统一语义改为“先按软件账本回0，再按回零反方向做本地找补”。
     * 这里提前记住原本位于零点哪一侧，后续一旦200ms观察窗失败，
     * 就直接从软件0点朝另一侧做固定窗口慢搜。 */
    *refine_from_positive = (current_pos >= 0.0f) ? 1U : 0U;
    if (settle_start_tick != NULL) {
        /* 发起新一轮软件回零前先清零窗口 tick。
         * 这一步是为了保证“是否已进入200ms观察窗”只由当前轮状态决定，
         * 不受上一轮成功/失败/中止残留影响。 */
        *settle_start_tick = 0U;
    }
    /* 软回零主运动段钉住翻倍前的生产默认速度，不跟随生产提速；
     * 回零结束/中止时由 XYRefRestoreDefaultSpeeds() 统一恢复生产速度 */
    Axis_SetSpeed_RPM((axis == MOTOR_AXIS_X) ? AXIS_X : AXIS_Y,
                      (axis == MOTOR_AXIS_X) ? XY_SOFT_HOME_SPEED_X_RPM : XY_SOFT_HOME_SPEED_Y_RPM);
    /* 清掉按距选速的加减速增强标志，软回零全程用原始加减速 */
    Axis_SetRampBoost((axis == MOTOR_AXIS_X) ? AXIS_X : AXIS_Y, 0U);
    st = Production_Motor_Home(axis);
    if (st == MOTOR_OK || st == MOTOR_BUSY) {
        *axis_state = XY_REF_AXIS_SOFT_HOME;
        return 1U;
    }

    SortingStateMachine_RecordXYReferenceDiag(sm, axis, XY_REF_DIAG_WINDOW_MOVE_START_FAILED);
    *axis_state = XY_REF_AXIS_FAULT;
    return 0U;
}

/**
  * @brief  推进某一轴的正式 XY 回零链
  * @retval 1=本轴仍在正常推进或已完成, 0=本轴失败/中止
  * @note   这里本质是在跑一个小状态机：
  *         软件回零先把账本拉回近零，再给参考输入一个静稳观察窗，
  *         观察窗还没命中时才做小范围慢搜找补。
  */
static uint8_t XYRefAdvanceFormalHomeAxis(SortingStateMachine_t* sm, MotorAxis_t axis) {
    uint8_t* axis_state;
    uint8_t from_positive;
    uint32_t* settle_start_tick;
    float current_pos = 0.0f;
    float search_distance_mm;
    Motor_Status_t st;

    if (sm == NULL) {
        return 0U;
    }

    axis_state = (axis == MOTOR_AXIS_X) ? &sm->xy_ref_x_state : &sm->xy_ref_y_state;
    from_positive = (axis == MOTOR_AXIS_X) ?
                    sm->xy_ref_x_refine_from_positive :
                    sm->xy_ref_y_refine_from_positive;
    settle_start_tick = XYRefSoftHomeSettleTickPtr(sm, axis);
    if (*axis_state == XY_REF_AXIS_DONE) {
        return 1U;
    }
    if (*axis_state == XY_REF_AXIS_FAULT || *axis_state == XY_REF_AXIS_ABORTED) {
        return 0U;
    }

    Production_Motor_GetPosition(axis, &current_pos);

    if (*axis_state == XY_REF_AXIS_SOFT_HOME) {
        if (!Production_Motor_IsReached(axis)) {
            /* 软件回零主运动还没结束，先等，不启动静稳窗口。 */
            return 1U;
        }

        if (settle_start_tick == NULL) {
            *axis_state = XY_REF_AXIS_FAULT;
            return 0U;
        }

        if (*settle_start_tick == 0U) {
            /* 这里是本轮 soft-home 到位后的“第一拍”：
             * 1. 先把软件坐标收口到0
             * 2. 清掉普通 Resume 语义，避免后续把参考校准误当成普通续跑
             * 3. 只记录观察窗起点，不立刻冲去找补
             *
             * 这正是这次补丁的核心：
             * 给机械停稳/光电延迟一个缓冲窗口，压住“刚到位但传感器慢半拍”造成的误找补。 */
            Production_Motor_SetPosition(axis, 0.0f);
            Production_Motor_ClearResumeAxis(axis);
            *settle_start_tick = osKernelGetTickCount();
            return 1U;
        }

        Production_Motor_GetPosition(axis, &current_pos);
        if (XYRefInputIsStable(axis)) {
            /* 观察窗内命中参考点，直接以当前零点收口成功，不再进入找补。 */
            *settle_start_tick = 0U;
            *axis_state = XY_REF_AXIS_DONE;
            return 1U;
        }

        if ((osKernelGetTickCount() - *settle_start_tick) < (XY_REF_SOFT_HOME_SETTLE_MS)) {
            /* 观察窗还没到期，继续等。
             * 这里保持 axis_state 仍是 XY_REF_AXIS_SOFT_HOME，
             * 是为了最小化改动，复用现有 SafetyMonitor 对 SOFT_HOME 的白名单放宽。 */
            return 1U;
        }

        /* 观察窗走完仍未命中时，直接从软件0点按回零反方向做一段固定窗口慢搜。
         * 不再先回同侧窗口边缘再横穿另一侧，避免把“安全小窗找补”做成大范围兜底。 */
        if (XYRefInputIsStable(axis)) {
            *settle_start_tick = 0U;
            *axis_state = XY_REF_AXIS_DONE;
            return 1U;
        }

        search_distance_mm = from_positive ? -XYRefExtendBudgetMm(axis) : XYRefExtendBudgetMm(axis);
        st = Production_Motor_StartXYReferenceSlowSearch(axis,
                                                         search_distance_mm,
                                                         XYRefSearchRpm(axis));
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            *settle_start_tick = 0U;
            *axis_state = XY_REF_AXIS_SLOW_SEARCH;
            return 1U;
        }

        *settle_start_tick = 0U;
        SortingStateMachine_RecordXYReferenceDiag(sm, axis, XY_REF_DIAG_SEARCH_MOVE_START_FAILED);
        *axis_state = XY_REF_AXIS_FAULT;
        return 0U;
    }

    if (*axis_state == XY_REF_AXIS_SLOW_SEARCH) {
        if (!Production_Motor_IsXYReferenceActive(axis)) {
            if (fabsf(current_pos) <= 0.01f) {
                *axis_state = XY_REF_AXIS_DONE;
                return 1U;
            }
            SortingStateMachine_RecordXYReferenceDiag(sm, axis, XY_REF_DIAG_ACTIVE_STATE_LOST);
            *axis_state = XY_REF_AXIS_FAULT;
            return 0U;
        }

        if (Production_Motor_IsReached(axis)) {
            (void)Production_Motor_CancelXYReferenceSearch(axis);
            SortingStateMachine_RecordXYReferenceDiag(sm, axis, XY_REF_DIAG_SEARCH_MISS);
            *axis_state = XY_REF_AXIS_FAULT;
            return 0U;
        }
    }

    return 1U;
}

/**
  * @brief  判断 X/Y 两轴正式回零链是否都已完成
  * @note   这里只看“流程状态是否 done”，不额外读 GPIO/位置，
  *         因为这些真值已经在各自轴状态机里收口过一遍了。
  */
static uint8_t XYRefFormalHomeCompleted(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0U;
    }

    return (sm->xy_ref_x_state == XY_REF_AXIS_DONE &&
            sm->xy_ref_y_state == XY_REF_AXIS_DONE) ? 1U : 0U;
}

static void XYRefNoteProcessedSample(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    if (sm->xy_ref_processed_count_since_last_success < UINT32_MAX) {
        sm->xy_ref_processed_count_since_last_success++;
    }
}

/**
  * @brief  将当前样品按正常完成收账，并在需要时切入暂停回零
  * @note   这里统一复用 COVER 末尾的完成副作用，避免 PLACE 特例另抄半套逻辑。
  */
static void CompleteCurrentSampleAndHandlePause(SortingStateMachine_t* sm) {
    uint8_t completed_zone_id;
    uint8_t complete_reason = 0U;
    uint8_t index;

    if (sm == NULL || !sm->has_current_sample) {
        return;
    }

    completed_zone_id = sm->current_sample.zone_id;

    index = SampleQueue_FindByIdentifier(&sm->sample_queue,
                                         sm->current_sample_timestamp,
                                         sm->current_sample_sequence);
    if (index != 0xFF) {
        SampleData_t sample_snapshot;

        if (SampleQueue_PeekAt(&sm->sample_queue, index, &sample_snapshot) == 0) {
            completed_zone_id = sample_snapshot.zone_id;
        }

        SampleQueue_RemoveAt(&sm->sample_queue, index);
    }

    if (completed_zone_id >= 1U && completed_zone_id <= 6U) {
        Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
    }

    ResetWorkSteps(sm);
    ClearCurrentSampleContext(sm);
    XYRefNoteProcessedSample(sm);

    if (sm->pause_pending) {
        if (sm->vacuum_on) {
            VacuumOff();
            sm->vacuum_on = 0U;
        }

        sm->work_state = WORK_STATE_IDLE;
        sm->sys_state = SYS_STATE_STANDBY;
        SortingStateMachine_StartHoming(sm);
        return;
    }

    EnterState(sm, WORK_STATE_IDLE);
}

static void XYRefFinalizeSuccess(SortingStateMachine_t* sm, TickType_t now_tick) {
    if (sm == NULL) {
        return;
    }

    /* 成功后的收尾口径统一固定：
     * - 清掉 need_recalib
     * - 重置样品计数和空闲计时
     * - 恢复生产态默认速度
     * 避免把校准态的慢速/待维护标记遗留到正常生产。 */
    sm->xy_ref_active = 0U;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->xy_ref_x_need_recalib = 0U;
    sm->xy_ref_y_need_recalib = 0U;
    sm->xy_ref_x_refine_from_positive = 1U;
    sm->xy_ref_y_refine_from_positive = 1U;
    /* 成功收尾后必须把窗口 tick 也清掉。
     * 否则下一轮校准即便状态已重置，调试时也会看到一个“看起来还在观察窗”的脏时间戳。 */
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;
    sm->xy_ref_last_success_tick = (uint32_t)now_tick;
    sm->xy_ref_processed_count_since_last_success = 0U;
    sm->xy_ref_idle_armed_tick = (uint32_t)now_tick;
    sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
    XYRefRestoreDefaultSpeeds();
}

/**
  * @brief  判断当前是否满足启动一次自动 XY 维护校准的空窗条件
  * @note   重点不是“够不够久”，而是“当前有没有别的事绝对不能打断”。
  *         所以它会把样品、暂停、人工调整、参考链等现场全排干净再放行。
  */
static uint8_t XYRefShouldStartAutoMaint(const SortingStateMachine_t* sm, TickType_t now_tick) {
    if (sm == NULL) {
        return 0U;
    }

    /* 二代机禁用自动维护校准：
     * 二代机使用角落回零建立坐标系，零点在分拣区域中心，
     * 自动维护会误触发移动到限位点（角落），导致生产中机器突然跑偏。
     * 如需重新校准坐标系，应通过上位机发送回零命令。 */
    (void)now_tick;  /* 消除未使用参数警告 */
    return 0U;

#if 0  /* 以下为一代机自动维护逻辑，二代机不再使用 */
    /* 自动维护只允许在“运行中但完全空闲”的窗口触发：
     * 没有当前样品、没有排队样品、没有暂停/复位/人工调整、也没有正在跑的参考链。 */
    if (sm->sys_state != SYS_STATE_RUNNING ||
        sm->work_state != WORK_STATE_IDLE ||
        sm->has_current_sample ||
        sm->pause_pending ||
        sm->reset_pending ||
        sm->vertical_adjust_pending ||
        sm->axis_adjust_pending ||
        sm->xy_ref_active ||
        SampleQueue_GetCount(&sm->sample_queue) != 0U) {
        return 0U;
    }

    if (sm->xy_ref_x_need_recalib || sm->xy_ref_y_need_recalib) {
        return 1U;
    }

    if (sm->xy_ref_processed_count_since_last_success >= XY_REF_PROCESSED_THRESHOLD) {
        return 1U;
    }

    if (sm->xy_ref_last_success_tick != 0U &&
        ((uint32_t)now_tick - sm->xy_ref_last_success_tick) >= (XY_REF_MAX_INTERVAL_MS)) {
        return 1U;
    }

    return 0U;
#endif
}

/**
  * @brief  判断当前是否允许进入手动调整场景
  * @note   手动调整只接受一个“完全干净的现场”：
  *         不能挂着样品、不能挂着自动维护、不能挂着 estop/homing 残留参考链。
  *         这里拦的几个特殊标志各有来头：
  *         - estop_deferred_pause_pending: 说明 ESTOP 前还有“当前样品收尾后暂停”的业务意图没兑现
  *         - formal_homing_restart_required: 说明正式回零链被打断，后面还欠一轮重启
  *         - estop_resume_safe_raise_pending / ZReferenceActive: 说明 Z 还有未收口的安全抬升或参考链
  *         这些东西只要还有一个没收完，人工调整进去就容易和恢复/回零链打架。
  */
static uint8_t IsManualAdjustSceneClear(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0U;
    }

    if (sm->work_state != WORK_STATE_IDLE ||
        sm->has_current_sample ||
        SampleQueue_GetCount(&sm->sample_queue) != 0U ||
        sm->vacuum_on ||
        sm->vertical_adjust_pending ||
        sm->axis_adjust_pending ||
        sm->xy_ref_active ||
        sm->estop_deferred_pause_pending ||
        sm->formal_homing_restart_required ||
        sm->estop_resume_safe_raise_pending ||
        Production_Motor_IsZReferenceActive()) {
        return 0U;
    }

    return 1U;
}

/**
  * @brief  启动一次自动 XY 维护校准
  * @retval 1=已成功进入自动维护流程, 0=启动失败
  * @note   这里本质是“调度层”，不是完整事务管理器。
  *         它负责决定这轮是全量 X/Y 重跑，还是只补 need_recalib 的那一轴；
  *         但如果某轴启动失败，不会在这里强行回滚另一轴，而是交还给上层统一故障收口。
  */
static uint8_t XYRefStartAutoMaint(SortingStateMachine_t* sm) {
    uint8_t partial_recalib_only;
    uint8_t start_x;
    uint8_t start_y;

    if (sm == NULL) {
        return 0U;
    }

    /* 若某轴只是被中止/诊断打脏，则允许只补那一轴；
     * 否则按整套 X/Y 正式参考重新走一轮。 */
    partial_recalib_only = (sm->xy_ref_x_need_recalib || sm->xy_ref_y_need_recalib) ? 1U : 0U;
    start_x = partial_recalib_only ? sm->xy_ref_x_need_recalib : 1U;
    start_y = partial_recalib_only ? sm->xy_ref_y_need_recalib : 1U;

    SortingStateMachine_ClearXYReferenceDiag(sm);
    sm->xy_ref_active = 1U;
    sm->xy_ref_mode = XY_REF_MODE_AUTO_MAINT;
    sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
    sm->xy_ref_x_state = XY_REF_AXIS_IDLE;
    sm->xy_ref_y_state = XY_REF_AXIS_IDLE;
    /* 自动维护和正式回零共用同一套 XY 引擎。
     * 每次起新一轮前都先清零观察窗 tick，避免上一轮未跑完的软回零窗口串进本轮。 */
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;

    if (start_x) {
        if (!XYRefStartFormalHomeAxis(sm, MOTOR_AXIS_X)) {
            return 0U;
        }
    } else {
        sm->xy_ref_x_state = XY_REF_AXIS_DONE;
    }

    if (start_y) {
        if (!XYRefStartFormalHomeAxis(sm, MOTOR_AXIS_Y)) {
            return 0U;
        }
    } else {
        sm->xy_ref_y_state = XY_REF_AXIS_DONE;
    }

    return 1U;
}

/**
  * @brief  中止当前自动 XY 维护流程
  * @param  sm: 状态机上下文
  * @param  abort_reason: 中止原因
  * @note   Abort 的口径不是“一刀切全部打脏”：
  *         已经 DONE 的轴保留成果，未完成的轴才重新挂 need_recalib。
  *         这样做是为了下次空窗维护时尽量只补缺口，别每次都把整套 X/Y 再重走一遍。
  */
static void XYRefAbortAutoMaint(SortingStateMachine_t* sm, uint8_t abort_reason) {
    if (sm == NULL) {
        return;
    }

    Production_Motor_EmergencyStop();
    Production_Motor_ClearResume();

    if (sm->xy_ref_x_state != XY_REF_AXIS_DONE) {
        (void)Production_Motor_CancelXYReferenceSearch(MOTOR_AXIS_X);
        sm->xy_ref_x_state = XY_REF_AXIS_ABORTED;
        sm->xy_ref_x_need_recalib = 1U;
    }

    if (sm->xy_ref_y_state != XY_REF_AXIS_DONE) {
        (void)Production_Motor_CancelXYReferenceSearch(MOTOR_AXIS_Y);
        sm->xy_ref_y_state = XY_REF_AXIS_ABORTED;
        sm->xy_ref_y_need_recalib = 1U;
    }

    sm->xy_ref_active = 0U;
    sm->xy_ref_mode = XY_REF_MODE_NONE;
    sm->xy_ref_idle_armed_tick = 0U;
    sm->xy_ref_pending_abort_reason = abort_reason;
    sm->xy_ref_x_refine_from_positive = 1U;
    sm->xy_ref_y_refine_from_positive = 1U;
    /* 自动维护被样品/急停等外部事件打断时，
     * 这轮 soft-home 观察窗口也随之作废，必须一起清掉。 */
    sm->xy_ref_x_soft_home_settle_start_tick = 0U;
    sm->xy_ref_y_soft_home_settle_start_tick = 0U;
    XYRefRestoreDefaultSpeeds();
}

/**
  * @brief  将当前TRACK样品的实时位置同步回队列
  * @note   它只回写位置快照，不改状态。
  *         典型用途是重规划前先把运行态镜像同步回账本，保证队列视角和当前样品视角别跑偏。
  */
static uint8_t SyncCurrentSampleBackToQueue(SortingStateMachine_t* sm) {
    uint8_t index;

    if (sm == NULL || !sm->has_current_sample) {
        return 0;
    }

    index = SampleQueue_FindByIdentifier(&sm->sample_queue,
                                         sm->current_sample_timestamp,
                                         sm->current_sample_sequence);
    if (index == 0xFF) {
        return 0;
    }

    return (SampleQueue_UpdateRealtimePosition(&sm->sample_queue,
                                               index,
                                               sm->current_sample.current_y_mm,
                                               sm->current_sample.last_update_tick_ms) == 0) ? 1U : 0U;
}

/**
  * @brief  TRACK阶段尝试受控重规划
  * @retval 1=本轮已处理（含重新下发XY或失败退出）, 0=继续走后续逻辑
  * @note   这不是“每个周期都重算一遍”，而是在传送带速度变化已超过阈值时，
  *         才尝试把当前TRACK样品重新算一遍拦截点，并且受最小间隔/下压保护窗口双重约束。
  */
static uint8_t TryReplanTrack(SortingStateMachine_t* sm,
                              float current_x,
                              float current_y,
                              uint32_t now_tick) {
    InterceptPlan_t new_plan;
    uint8_t result;
    float target_dx;
    float target_dy;
    uint32_t pickup_lead_time_ms;

    if (sm == NULL || !sm->has_current_sample || sm->track_replan_pending == 0) {
        return 0;
    }

    if ((now_tick - sm->track_last_plan_tick_ms) < TRACK_REPLAN_MIN_INTERVAL_MS) {
        return 0;
    }

    result = Intercept_Calculate(&sm->current_sample,
                                 now_tick,
                                 current_x,
                                 current_y,
                                 &new_plan);
    if (result != 0 || !new_plan.reachable) {
        AbortCurrentSample(sm, ERROR_INTERCEPT_FAIL, 2);
        return 1;
    }

    pickup_lead_time_ms = (uint32_t)Intercept_GetZDescentTimeMs();
    target_dx = (float)new_plan.intercept_x - (float)sm->intercept_plan.intercept_x;
    target_dy = (float)new_plan.intercept_y - (float)sm->intercept_plan.intercept_y;

    if ((fabsf(target_dx) < TRACK_REPLAN_TARGET_DELTA_MM &&
         fabsf(target_dy) < TRACK_REPLAN_TARGET_DELTA_MM) ||
        new_plan.eta_ms <= (pickup_lead_time_ms + TRACK_REPLAN_GUARD_MS)) {
        sm->track_replan_pending = 0;
        sm->track_last_plan_tick_ms = now_tick;
        sm->intercept_plan.eta_ms = Intercept_CalculateSampleArrivalTime(
            &sm->current_sample,
            now_tick,
            (float)sm->intercept_plan.intercept_y
        );
        UpdateTrackTimeout(sm, sm->intercept_plan.eta_ms);
        return 0;
    }

    {
        float dx = (float)new_plan.intercept_x - current_x;
        float dy = (float)new_plan.intercept_y - current_y;
        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        if (need_x || need_y) {
            Motor_Status_t sx = need_x ? Production_Motor_MoveRelative(MOTOR_AXIS_X, dx) : MOTOR_OK;
            Motor_Status_t sy = need_y ? Production_Motor_MoveRelative(MOTOR_AXIS_Y, dy) : MOTOR_OK;

            if (sx == MOTOR_BUSY || sy == MOTOR_BUSY) {
                return 0;
            }

            if (sx != MOTOR_OK || sy != MOTOR_OK) {
                AbortCurrentSample(sm, ERROR_POSITION_INVALID, 2);
                return 1;
            }
        }
    }

    sm->intercept_plan = new_plan;
    UpdateTrackTimeout(sm, sm->intercept_plan.eta_ms);
    sm->track_last_plan_tick_ms = now_tick;
    sm->track_replan_pending = 0;
    return 1;
}

/**
  * @brief  状态机主循环
  * @note   这函数是整机唯一的大路由。每轮固定做三件事：
  *         1. 先应用皮带改速，并把样品推进到统一 now_tick
  *         2. 再按 sys_state 处理 ESTOP / ERROR / PAUSE / HOMING / STANDBY / RUNNING
  *         3. 只有 RUNNING 下，才继续按 work_state 推进具体工艺
  *
  *         所以后面某个子状态里看到的 current_sample、队列位置、ETA、超时口径，
  *         都默认已经被这一轮主循环预处理过一次。
  */
void SortingStateMachine_Run(SortingStateMachine_t* sm) {
    uint32_t now_tick;

    if (sm == NULL) {
        return;
    }

    now_tick = osKernelGetTickCount();
    ApplyPendingConveyorSpeedUpdate(sm, now_tick);
    AdvanceTrackedSamples(sm, now_tick);

    /* 系统状态检查 */
    if (sm->sys_state == SYS_STATE_ESTOP) {
        /* 急停状态下也要清理过期样品（传送带继续运动） */
        CleanupExpiredSamples(sm);
        ProcessVerticalAdjust(sm);
        ProcessAxisAdjust(sm);
        return;
    }

    if (sm->sys_state == SYS_STATE_ERROR) {
        /* 故障状态下也要清理过期样品（传送带继续运动） */
        CleanupExpiredSamples(sm);
        ProcessVerticalAdjust(sm);
        ProcessAxisAdjust(sm);
        return;
    }

    if (sm->sys_state == SYS_STATE_PAUSE) {
        /* 暂停状态下也要清理过期样品（传送带继续运动） */
        CleanupExpiredSamples(sm);

        /* 允许在暂停态执行一次性Z轴垂直调整 */
        ProcessVerticalAdjust(sm);
        ProcessAxisAdjust(sm);
        CheckRivalResumeReadyTimeout(sm);

        /* 不执行工作状态机 */
        return;
    }

    if (sm->sys_state == SYS_STATE_HOMING) {
        /* 回零状态下也要清理过期样品（传送带继续运动） */
        CleanupExpiredSamples(sm);

        if (ProcessResetSafeRaise(sm)) {
            return;
        }

        /* 正式回零链固定分三段（Z 先行，先把垂直轴收到上参考安全高度）：
         * 1. Z 上参考收口（慢速爬行找 P05）
         * 2. X/Y 角落回零（向角落运动→传感器触发→锚定→移动到零点）
         * 3. 完成收口（侧链触发时延迟）
         * 任一环失败都直接转锁定故障，不做“半截自愈”。 */

        if (sm->homing_step == 0) {
            /* 第1段：Z 上参考收口先行 — 直接以传统慢速爬行向上找上参考点 P05。
             * 先把垂直轴抬到安全高度，再走 XY 角落回零；
             * 爬行窗口 90mm 大于 Z 轴最大下探深度（下参考 46mm），全程可覆盖 */
            Motor_Status_t st = Production_Motor_MoveZToUpperReferenceFormalCreep();
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->homing_step = 5U;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        } else if (sm->homing_step == 1) {
            /* 第2段推进：轮询传感器触发，停轴锚定 */
            uint8_t x_triggered = XL9555_ReadPin(XL9555_BIT_X_RIGHT);   /* P00 - X轴右限位 */
            uint8_t y_triggered = XL9555_ReadPin(XL9555_BIT_Y_REF);     /* P02 - Y轴限位 */
            uint8_t x_done = Production_Motor_IsReached(MOTOR_AXIS_X);
            uint8_t y_done = Production_Motor_IsReached(MOTOR_AXIS_Y);

            /* 超时检查 */
            if ((osKernelGetTickCount() - sm->homing_sensor_start_tick) >= CORNER_HOME_TIMEOUT_MS) {
                Production_Motor_StopAxis(MOTOR_AXIS_X);
                Production_Motor_StopAxis(MOTOR_AXIS_Y);
                sm->xy_ref_active = 0U;
                sm->xy_ref_mode = XY_REF_MODE_NONE;
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }

            /* 传感器触发 → 立刻停轴 + 锚定坐标为 0 */
            if (x_triggered && sm->xy_ref_x_state != XY_REF_AXIS_DONE) {
                Production_Motor_StopAxis(MOTOR_AXIS_X);
                Production_Motor_SetPosition(MOTOR_AXIS_X, 0.0f);
                sm->xy_ref_x_state = XY_REF_AXIS_DONE;
            }
            if (y_triggered && sm->xy_ref_y_state != XY_REF_AXIS_DONE) {
                Production_Motor_StopAxis(MOTOR_AXIS_Y);
                Production_Motor_SetPosition(MOTOR_AXIS_Y, 0.0f);
                sm->xy_ref_y_state = XY_REF_AXIS_DONE;
            }

            /* 两轴都完成 → 从角落移动到中心零点 */
            if (sm->xy_ref_x_state == XY_REF_AXIS_DONE &&
                sm->xy_ref_y_state == XY_REF_AXIS_DONE) {
                /* 恢复正常速度再走中心偏移（固定距离，无需低速认点） */
                XYRefRestoreDefaultSpeeds();
                Motor_Status_t mx = Production_Motor_MoveRelative(MOTOR_AXIS_X,
                    CORNER_HOME_OFFSET_X_MM);
                Motor_Status_t my = Production_Motor_MoveRelative(MOTOR_AXIS_Y,
                    -CORNER_HOME_OFFSET_Y_MM);

                if ((mx != MOTOR_OK && mx != MOTOR_BUSY) ||
                    (my != MOTOR_OK && my != MOTOR_BUSY)) {
                    sm->xy_ref_active = 0U;
                    sm->xy_ref_mode = XY_REF_MODE_NONE;
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                } else {
                    sm->homing_step = 2;
                }
            } else if ((x_done && sm->xy_ref_x_state != XY_REF_AXIS_DONE) ||
                       (y_done && sm->xy_ref_y_state != XY_REF_AXIS_DONE)) {
                /* 某轴到了软件限位但传感器没触发 → 失败 */
                Production_Motor_StopAxis(MOTOR_AXIS_X);
                Production_Motor_StopAxis(MOTOR_AXIS_Y);
                sm->xy_ref_active = 0U;
                sm->xy_ref_mode = XY_REF_MODE_NONE;
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        } else if (sm->homing_step == 2) {
            /* 第3段：等待 XY 移动到中心零点完成，整条回零链收口 */
            if (Production_Motor_IsReached(MOTOR_AXIS_X) &&
                Production_Motor_IsReached(MOTOR_AXIS_Y)) {
                /* 偏移到位 = 停靠点（机械中心），账本重新锚定为 (0,0)；
                   区域/棉区/分拣区坐标常量均以此零点为原点（与冒烟测试同口径）。
                   缺失时原点漂在角落传感器上，所有目标点整体偏移 (+675,-765)，
                   TRACK 一解算就直冲 Y+ 物理极限 */
                Production_Motor_SetPosition(MOTOR_AXIS_X, 0.0f);
                Production_Motor_SetPosition(MOTOR_AXIS_Y, 0.0f);
                Production_Motor_ClearResumeAxis(MOTOR_AXIS_X);
                Production_Motor_ClearResumeAxis(MOTOR_AXIS_Y);
                sm->xy_ref_active = 0U;
                sm->xy_ref_mode = XY_REF_MODE_NONE;
                sm->xy_ref_last_success_tick = osKernelGetTickCount();
                sm->xy_ref_processed_count_since_last_success = 0U;
                sm->xy_ref_idle_armed_tick = sm->xy_ref_last_success_tick;
                sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
                sm->xy_ref_x_need_recalib = 0U;
                sm->xy_ref_y_need_recalib = 0U;
                sm->formal_homing_restart_required = 0U;
                if (sm->sensor_triggered_motor_id != 0U) {
                    sm->homing_complete_delay_start_tick = osKernelGetTickCount();
                    sm->homing_step = 7U;
                } else {
                    FinishFormalHoming(sm);
                }
            }
        } else if (sm->homing_step == 5U) {
            /* 第1段推进：等待 Z 上参考闭环收口完成（慢速爬行），随后启动 XY 角落回零 */
            ZReferenceProgress_t z_progress = Production_Motor_ProcessZReferenceSearch();
        
            if (z_progress == Z_REF_PROGRESS_FAULT) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }
        
            if (z_progress == Z_REF_PROGRESS_DONE ||
                (!Production_Motor_IsZReferenceActive() && Production_Motor_IsReached(MOTOR_AXIS_Z))) {
                /* Z 已锚定到上参考点，启动 XY 角落回零 — 初始化，向角落方向运动 */
                SortingStateMachine_ClearXYReferenceDiag(sm);
                sm->xy_ref_active = 1U;
                sm->xy_ref_mode = XY_REF_MODE_CORNER_HOME;
                sm->xy_ref_x_state = XY_REF_AXIS_SOFT_HOME;
                sm->xy_ref_y_state = XY_REF_AXIS_SOFT_HOME;
                sm->homing_sensor_start_tick = osKernelGetTickCount();

                /* 角落搜索阶段降速，避免高速冲过光电传感器；
                 * 同时清掉按距选速的加减速增强标志，回零链全程用原始加减速 */
                Axis_SetRampBoost(AXIS_X, 0U);
                Axis_SetRampBoost(AXIS_Y, 0U);
                Axis_SetSpeed_RPM(AXIS_X, CORNER_HOME_SPEED_RPM);
                Axis_SetSpeed_RPM(AXIS_Y, CORNER_HOME_SPEED_RPM*2);

                /* X 轴向负方向运动（向左），目标为软件限位 */
                Motor_Status_t sx = Production_Motor_MoveRelative(MOTOR_AXIS_X,
                    MIN_POSITION_X_MM);
                /* Y 轴向正方向运动（向远端），目标为软件限位 */
                Motor_Status_t sy = Production_Motor_MoveRelative(MOTOR_AXIS_Y,
                    MAX_POSITION_Y_MM);

                if ((sx != MOTOR_OK && sx != MOTOR_BUSY) ||
                    (sy != MOTOR_OK && sy != MOTOR_BUSY)) {
                    sm->xy_ref_active = 0U;
                    sm->xy_ref_mode = XY_REF_MODE_NONE;
                    EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                } else {
                    sm->homing_step = 1;
                }
            }
        } else if (sm->homing_step == 7U) {
            /* 第3段收尾：侧链触发的延后处理 */
            uint32_t elapsed = osKernelGetTickCount() - sm->homing_complete_delay_start_tick;
        
            if (elapsed >= RIVAL_HOMING_COMPLETE_DELAY_MS) {
                FinishFormalHoming(sm);
            }
        }
        return;
    }

    /* STANDBY状态：待机期间继续清理过期样品（传送带继续运动） */
    if (sm->sys_state == SYS_STATE_STANDBY) {
        CleanupExpiredSamples(sm);
        ProcessVerticalAdjust(sm);
        ProcessAxisAdjust(sm);
        return;
    }

    if (sm->sys_state != SYS_STATE_RUNNING) {
        /* 非运行状态，不执行工作状态机 */
        return;
    }

    /* ESTOP恢复后的续跑需要跨多个周期推进，尤其 Z 轴要先完成松闸准备。
     * 所以这里每轮都先 pump 一下 Resume，而不是假设 START 那一刻已经全恢复完。 */
    if (Production_Motor_Resume() != 0U) {
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return;
    }

    /* RUNNING状态：正常工作期间定期清理过期样品 */
    CleanupExpiredSamples(sm);

    /*
     * ESTOP恢复后，如果急停发生在PICKUP未吸住阶段，必须先把Z轴抬回安全位，
     * 再允许重新进入IDLE/TRACK。不能带着半蹲姿态直接去重新追样品。
     */
    if (ProcessEstopResumeSafeRaise(sm)) {
        return;
    }

    /* 检查状态超时（除了IDLE状态） */
    if (sm->work_state != WORK_STATE_IDLE) {
        if (CheckStateTimeout(sm)) {
            /* 超时已处理，直接返回 */
            return;
        }
    }

    /* 工作状态机 */
    switch (sm->work_state) {
        case WORK_STATE_IDLE:
            State_Idle(sm);
            break;

        case WORK_STATE_TRACK:
            State_Track(sm);
            break;

        case WORK_STATE_PICKUP:
            State_Pickup(sm);
            break;

        case WORK_STATE_MOVE:
            State_Move(sm);
            break;

        case WORK_STATE_PLACE:
            State_Place(sm);
            break;

        case WORK_STATE_GETFOAM:
            State_GetFoam(sm);
            break;

        case WORK_STATE_COVER:
            State_Cover(sm);
            break;

        default:
            EnterState(sm, WORK_STATE_IDLE);
            break;
    }
}

/*
 * ============================= 上位机命令入口 ===============================
 *
 * 这一段负责把协议包翻译成状态机动作：
 * - 先做 frame 长度和当前场景合法性判断
 * - 再回 ACK / ACKResult
 * - 最后才真正触发 Start/Pause/Reset/手调等动作
 *
 * 这样做的目的很直接：别一边回“已接受”，一边底层状态其实根本不允许执行。
 * ========================================================================
 */

/**
  * @brief  解析样品包的 ACK 结果
  * @note   这里只负责把 AddSample() 的返回值翻译成协议层 ACKResult，
  *         不直接发串口，让 ProcessCommand() 保持统一回复出口。
  */
static AckResultCode_t ResolveSampleDataAckResult(SortingStateMachine_t* sm, const UartFrame_t* frame) {
    VisionCoordinatePacket_t* packet;
    uint8_t add_result;

    if (sm == NULL || frame == NULL || frame->payload_len != sizeof(VisionCoordinatePacket_t)) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (IsRivalResumeBusyTransition(sm)) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    packet = (VisionCoordinatePacket_t*)frame->payload;

#ifdef DEBUG_ZONE_WATCH
    /* 滚动记录最近两帧的完整字段，供 Watch 同屏对比 */
    g_dbg_zone_record[0] = g_dbg_zone_record[1];
    g_dbg_zone_record[1].zone_id  = packet->zone_id;
    g_dbg_zone_record[1].camera_x = packet->camera_x;
    g_dbg_zone_record[1].length_x = packet->length_x;
    g_dbg_zone_record[1].width_y  = packet->width_y;
    g_dbg_zone_frame_count++;
#endif

    add_result = SortingStateMachine_AddSample(sm, 
                                               packet->zone_id, 
                                               packet->camera_x,
                                               packet->length_x,
                                               packet->width_y);
    if (add_result == 0U) {
        return ACK_RESULT_ACCEPTED;
    }
    if (add_result == 1U) {
        return ACK_RESULT_QUEUE_FULL;
    }
    return ACK_RESULT_INVALID_PARAM;
}

/**
  * @brief  解析 START 命令的 ACK 结果
  * @note   START 能不能受理，不只看 sys_state：
  *         - 手动调整忙时要拒绝
  *         - HOMING 过渡中要拒绝
  *         - 只有 STANDBY / PAUSE / ESTOP 这些“可起跑”态才会返回 ACCEPTED
  */
static AckResultCode_t ResolveStartAckResult(SortingStateMachine_t* sm, const UartFrame_t* frame) {
    if (sm == NULL) {
        return ACK_RESULT_INVALID_STATE;
    }

    if (frame == NULL || frame->payload_len != 0U) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (sm->vertical_adjust_pending || sm->axis_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (IsRivalResumeBusyTransition(sm)) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (sm->sys_state == SYS_STATE_HOMING) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (sm->rival_resume_gate_pending != 0U &&
        sm->rival_resume_start_accepted == 0U &&
        sm->sys_state == SYS_STATE_PAUSE) {
        return ACK_RESULT_ACCEPTED;
    }

    if (sm->sys_state == SYS_STATE_STANDBY ||
        sm->sys_state == SYS_STATE_PAUSE ||
        sm->sys_state == SYS_STATE_ESTOP) {
        return ACK_RESULT_ACCEPTED;
    }

    return ACK_RESULT_INVALID_STATE;
}

/**
  * @brief  处理接收到的命令
  * @note   这是串口协议层到状态机的主入口。每个 case 都可以理解成：
  *         “这条命令允许在什么场景进来，先回什么 ACK，再驱动哪个状态机 API”。
  */
void SortingStateMachine_ProcessCommand(SortingStateMachine_t* sm, const UartFrame_t* frame) {
    if (sm == NULL || frame == NULL) {
        return;
    }

    /* 地址过滤：只处理发往本机的帧 */
    if (frame->address != DEVICE_ADDRESS) {
        return;
    }

    switch (frame->cmd) {

        /* ---- 身份查询 ---- */
        case CMD_QUERY_IDENTITY:
        {
            /* payload = [0x00] + "型号|MCU|序列号|固件版本" UTF-8（不含\0） */
            const char* id_str = IDENTITY_STRING;
            uint16_t str_len = (uint16_t)strlen(id_str);
            uint8_t id_buf[1 + 64];
            id_buf[0] = 0x00;  /* result_code = 成功 */
            memcpy(&id_buf[1], id_str, str_len);
            Production_UART_SendFrame(sm->huart, DEVICE_ADDRESS, frame->sequence,
                                      CMD_QUERY_IDENTITY | 0x80,
                                      id_buf, 1 + str_len);
            break;
        }

        /* ---- 心跳 ----
         * 上位机对心跳应答走 _handle_status_payload，不走 _handle_command_ack。
         * 必须返回 result_code + 简要状态（state/homed/emergency/alarm），
         * 否则上位机认为格式无效，3 秒后判定通信断开。 */
        case CMD_HEARTBEAT:
        {
            uint8_t hb_buf[6];
            hb_buf[0] = 0x00;  /* result_code = 成功 */
            hb_buf[1] = Production_UART_MapSystemState(sm->sys_state);
            hb_buf[2] = sm->homed;
            hb_buf[3] = (sm->sys_state == SYS_STATE_ESTOP) ? 1U : 0U;
            hb_buf[4] = 0x00;  /* alarm_code low byte */
            hb_buf[5] = 0x00;  /* alarm_code high byte */
            Production_UART_SendFrame(sm->huart, DEVICE_ADDRESS, frame->sequence,
                                      CMD_HEARTBEAT | 0x80, hb_buf, sizeof(hb_buf));
            break;
        }

        /* ---- 查询完整状态 ---- */
        case CMD_QUERY_FULL_STATUS:
            Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
            break;

        /* ---- 视觉坐标/样品数据 ---- */
        case CMD_SEND_VISION_COORD: {
            AckResultCode_t result = ResolveSampleDataAckResult(sm, frame);
            Production_UART_SendACK(sm->huart, CMD_SEND_VISION_COORD, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }

        /* ---- 开始生产 ---- */
        case CMD_START_PRODUCTION:
            /* START 受理与对手机链路解耦：无论 ENABLE_RIVAL_LINK 与否都正常 ACK 并启动；
             * 仅对手机清报警通知（RIVAL_LINK_UART 为 NULL）仍由 ENABLE_RIVAL_LINK 门控 */
            {
                AckResultCode_t result = ResolveStartAckResult(sm, frame);
                Production_UART_SendACK(sm->huart, CMD_START_PRODUCTION, frame->sequence,
                                        (uint8_t)result, ACK_STAGE_COMPLETED);
                if (result == ACK_RESULT_ACCEPTED) {
#if ENABLE_RIVAL_LINK
                    RivalProtocol_SendClearAlarm(RIVAL_LINK_UART);
#endif
                    (void)SortingStateMachine_Start(sm);
                }
            }
            break;

        /* ---- 暂停生产 ---- */
        case CMD_PAUSE_PRODUCTION:
            if (IsRivalResumeBusyTransition(sm)) {
                Production_UART_SendACK(sm->huart, CMD_PAUSE_PRODUCTION, frame->sequence,
                                        ACK_RESULT_BUSY_TRANSITION, ACK_STAGE_COMPLETED);
                break;
            }
            SortingStateMachine_Pause(sm);
            Production_UART_SendACK(sm->huart, CMD_PAUSE_PRODUCTION, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* ---- 急停 ---- */
        case CMD_EMERGENCY_STOP:
            if (IsRivalResumeBusyTransition(sm)) {
                Production_UART_SendACK(sm->huart, CMD_EMERGENCY_STOP, frame->sequence,
                                        ACK_RESULT_BUSY_TRANSITION, ACK_STAGE_COMPLETED);
                break;
            }
            SortingStateMachine_EmergencyStop(sm);
            Production_UART_SendACK(sm->huart, CMD_EMERGENCY_STOP, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* ---- 复位 ---- */
        case CMD_RESET_DEVICE:
            if (IsRivalResumeBusyTransition(sm) ||
                (sm->sys_state == SYS_STATE_PAUSE && sm->rival_resume_gate_pending != 0U)) {
                Production_UART_SendACK(sm->huart, CMD_RESET_DEVICE, frame->sequence,
                                        ACK_RESULT_BUSY_TRANSITION, ACK_STAGE_COMPLETED);
                break;
            }
            SortingStateMachine_Reset(sm);
            Production_UART_SendACK(sm->huart, CMD_RESET_DEVICE, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* ---- 传送带控制 ---- */
        case CMD_CONVEYOR_CONTROL: {
            if (IsRivalResumeBusyTransition(sm)) {
                Production_UART_SendACK(sm->huart, CMD_CONVEYOR_CONTROL, frame->sequence,
                                        ACK_RESULT_BUSY_TRANSITION, ACK_STAGE_COMPLETED);
                break;
            }
            if (frame->payload_len >= sizeof(ConveyorControlPacket_t)) {
                ConveyorControlPacket_t* packet = (ConveyorControlPacket_t*)frame->payload;
                /* 单位转换: μm/s → mm/s（取绝对值，方向由 direction_code 决定） */
                float speed_mm_s = (float)packet->speed_um_s / 1000.0f;
                if (speed_mm_s < 0.0f) {
                    speed_mm_s = -speed_mm_s;
                }

                /* 1) 硬件层：按上位机指令改 TIM3 脉冲频率 / 方向 / 停止（无使能线） */
                Conveyor_Apply(packet->direction_code, speed_mm_s);

                /* 2) 追踪账本：正转运行时同步样品追踪速度，保持拦截计算一致 */
                if (packet->direction_code == 1U) {
                    SortingStateMachine_SetConveyorSpeed(sm, speed_mm_s);
                }
            }
            Production_UART_SendACK(sm->huart, CMD_CONVEYOR_CONTROL, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;
        }

        /* ---- 点动轴 (合并旧 VERTICAL/X/Y/ZONE_LIFT_ADJUST) ---- */
        case CMD_JOG_AXIS: {
            AckResultCode_t result = ACK_RESULT_INVALID_PARAM;
            if (frame->payload_len >= sizeof(JogAxisPacket_t)) {
                JogAxisPacket_t* pkt = (JogAxisPacket_t*)frame->payload;
                /* 单位转换: μm → mm, μm/s → mm/s */
                float distance_mm = (float)pkt->step_um / 1000.0f * pkt->direction;
                switch (pkt->axis_id) {
                    case 1: /* X */
                        result = RequestAxisAdjust(sm, MOTOR_AXIS_X, distance_mm);
                        break;
                    case 2: /* Y */
                        result = RequestAxisAdjust(sm, MOTOR_AXIS_Y, distance_mm);
                        break;
                    case 3: /* Z */
                        result = RequestVerticalAdjust(sm, distance_mm);
                        break;
                    default:
                        result = ACK_RESULT_INVALID_PARAM;
                        break;
                }
            }
            Production_UART_SendACK(sm->huart, CMD_JOG_AXIS, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }

        /* ---- 单轴回零 ---- */
        case CMD_HOME_AXIS: {
            AckResultCode_t result = ACK_RESULT_INVALID_PARAM;
            if (frame->payload_len >= 1) {
                uint8_t axis_id = frame->payload[0];
                if (axis_id == 1 || axis_id == 2) {
                    /* X/Y 单轴回零 — 仅在 HOMING 或 PAUSE 状态下允许 */
                    if (sm->sys_state == SYS_STATE_HOMING ||
                        sm->sys_state == SYS_STATE_PAUSE) {
                        MotorAxis_t axis = (axis_id == 1) ? MOTOR_AXIS_X : MOTOR_AXIS_Y;
                        uint8_t ok = XYRefStartFormalHomeAxis(sm, axis);
                        result = ok ? ACK_RESULT_ACCEPTED : ACK_RESULT_INVALID_STATE;
                    } else {
                        result = ACK_RESULT_INVALID_STATE;
                    }
                } else if (axis_id == 3) {
                    /* Z 轴回零 — Z 回零嵌入全轴流程，单独请求时启动全轴回零 */
                    if (sm->sys_state == SYS_STATE_STANDBY) {
                        uint8_t ok = SortingStateMachine_StartHoming(sm);
                        result = ok ? ACK_RESULT_ACCEPTED : ACK_RESULT_INVALID_STATE;
                    } else {
                        result = ACK_RESULT_INVALID_STATE;
                    }
                } else {
                    result = ACK_RESULT_INVALID_PARAM;
                }
            }
            Production_UART_SendACK(sm->huart, CMD_HOME_AXIS, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }

        /* ---- 全轴回零 ---- */
        case CMD_HOME_ALL_AXES: {
            AckResultCode_t result = ACK_RESULT_INVALID_STATE;
            if (sm->sys_state == SYS_STATE_STANDBY) {
                uint8_t ok = SortingStateMachine_StartHoming(sm);
                result = ok ? ACK_RESULT_ACCEPTED : ACK_RESULT_INVALID_STATE;
            }
            Production_UART_SendACK(sm->huart, CMD_HOME_ALL_AXES, frame->sequence,
                                    (uint8_t)result, ACK_STAGE_COMPLETED);
            break;
        }

        /* ---- 停止所有轴 ---- */
        case CMD_STOP_ALL_AXES:
            Production_Motor_EmergencyStop();
            Production_UART_SendACK(sm->huart, CMD_STOP_ALL_AXES, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* ---- 设置数字输出 (stub) ---- */
        case CMD_SET_DIGITAL_OUTPUT:
            Production_UART_SendACK(sm->huart, CMD_SET_DIGITAL_OUTPUT, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* ---- 查询轴状态 (stub) ---- */
        case CMD_QUERY_AXIS_STATUS:
            Production_UART_SendACK(sm->huart, CMD_QUERY_AXIS_STATUS, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        /* ---- 查询 IO 状态 (stub) ---- */
        case CMD_QUERY_IO:
            Production_UART_SendACK(sm->huart, CMD_QUERY_IO, frame->sequence,
                                    ACK_RESULT_ACCEPTED, ACK_STAGE_COMPLETED);
            break;

        default:
            break;
    }
}

/**
  * @brief  添加样品到队列
  * @note   满框检测：由第二下位机光电传感器触发，通过0x77→0xBB链路实现
  * @note   这里做的是“入账”，不是立刻开始追踪。
  *         真正何时进入 TRACK，要等 IDLE 按 current_y 从队列里挑出最该先处理的那颗。
  */
uint8_t SortingStateMachine_AddSample(SortingStateMachine_t* sm, 
                                      uint8_t zone_id, 
                                      float camera_x,
                                      float length_x,
                                      float width_y) {
    if (sm == NULL) {
        return 1;
    }

    /* 创建样品数据（包含尺寸信息，用于动态区域规划） */
    SampleData_t sample;
    Intercept_CreateSampleData(&sample, zone_id, camera_x, length_x, width_y, osKernelGetTickCount());

    /* 入队 */
    if (SampleQueue_Push(&sm->sample_queue, &sample) != 0) {
        /* 队列已满：记录错误但不打断整机，也不上报0xCC触发上位机fault */
        sm->last_error = ERROR_QUEUE_FULL;
        return 1;  /* 返回队列满，但系统继续运行 */
    }

    return 0;
}

/**
  * @brief  开始工作
  * @note   START 的职责不是粗暴把 sys_state 改成 RUNNING，而是按当前现场裁决：
  *         - STANDBY / PAUSE 直接切 RUNNING
  *         - ESTOP 先判断能不能 Resume
  *         - 若正式 HOMING 曾被 ESTOP 打断，则必须先整轮重跑 HOMING
  */
uint8_t SortingStateMachine_Start(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1;
    }

    /* 保存旧状态(用于判断是否从ESTOP恢复) */
    SystemState_t prev_state = sm->sys_state;

    /* 允许从 STANDBY、PAUSE 或 ESTOP 启动 */
    if (prev_state == SYS_STATE_STANDBY ||
        prev_state == SYS_STATE_PAUSE ||
        prev_state == SYS_STATE_ESTOP) {
        if (prev_state == SYS_STATE_PAUSE &&
            sm->rival_resume_gate_pending != 0U) {
            sm->rival_resume_start_accepted = 1U;
            sm->rival_resume_wait_start_tick = osKernelGetTickCount();
            NotifyHostLiftingStatus(sm);
            if (sm->rival_resume_ready_received != 0U) {
                ClearRivalResumeGate(sm);
                sm->sys_state = SYS_STATE_RUNNING;
                Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
            }
            return 0;
        }

        sm->rival_resume_expected_motor_id = 0U;

        /* 如果从 ESTOP 恢复，先判定是否允许普通 Resume。
         * 若正式 HOMING 曾被打断，则必须先重走 HOMING，不能带着半截参考链直接 RUNNING。 */
        if (prev_state == SYS_STATE_ESTOP) {
            if (sm->formal_homing_restart_required) {
                sm->formal_homing_restart_required = 0U;
                sm->estop_deferred_pause_pending = 0U;
                /* ESTOP 打断正式 HOMING 后，START 的第一步只是重新跑完整回零链。
                 * 这轮 START 不会直接进入 RUNNING，因此这里借用 pause_pending
                 * 让回零完成后明确给上位机回一个 PAUSED 终态，避免前台只能靠超时猜。 */
                sm->pause_pending = 1U;
                sm->sys_state = SYS_STATE_STANDBY;
                SortingStateMachine_StartHoming(sm);
                return 0;
            }
            if (Production_Motor_Resume() != 0U) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return 0;
            }
            if (sm->estop_deferred_pause_pending) {
                sm->pause_pending = 1U;
                sm->estop_deferred_pause_pending = 0U;
            }
        }

        sm->sys_state = SYS_STATE_RUNNING;
        Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
        return 0;
    }

    return 1;
}

/**
  * @brief  暂停工作
  * @note   PAUSE 不是所有场景都立刻停：
  *         - IDLE / TRACK 可以尽快收口后回零
  *         - PICKUP / MOVE / PLACE / GETFOAM / COVER 往往要等当前样品做完当前步骤
  *         这是一条设备安全收尾语义，不是 PC 软件里那种纯逻辑暂停。
  */
uint8_t SortingStateMachine_Pause(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1;
    }

    if (sm->sys_state == SYS_STATE_RUNNING) {
        if (sm->xy_ref_mode == XY_REF_MODE_AUTO_MAINT && sm->xy_ref_active) {
            sm->pause_pending = 1U;
            sm->xy_ref_mode = XY_REF_MODE_CORNER_HOME;
            sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
            sm->sys_state = SYS_STATE_HOMING;
            sm->homing_step = 0U;  /* 角落回零从头开始 */
            return 0;
        }

        /* 检查当前工作状态 */
        WorkState_t current_work_state = sm->work_state;

        /* TRACK状态：未吸附，停止运动后回零 */
        if (current_work_state == WORK_STATE_TRACK) {
            /* ===== 第三轮修正：先停止XY运动 ===== */
            Production_Motor_EmergencyStop();

            /* ===== 第四轮修正：清除急停恢复标志(避免污染) ===== */
            Production_Motor_ClearResume();

            /* 回滚队列状态(第四轮修正：删除reason=2上报) */
            if (sm->has_current_sample) {
                Intercept_AdvanceSampleToTime(&sm->current_sample,
                                              Intercept_GetConveyorSpeed(),
                                              osKernelGetTickCount());
                (void)SyncCurrentSampleBackToQueue(sm);

                /* 回滚队列状态为PENDING */
                uint8_t index = SampleQueue_FindByIdentifier(&sm->sample_queue,
                                                              sm->current_sample_timestamp,
                                                              sm->current_sample_sequence);
                if (index != 0xFF) {
                    SampleQueue_UpdateStatus(&sm->sample_queue, index, SAMPLE_STATUS_PENDING);
                }
                ClearCurrentSampleContext(sm);
            }

            /* 设置暂停标志并启动回零 */
            sm->work_state = WORK_STATE_IDLE;
            sm->pause_pending = 1;
            sm->sys_state = SYS_STATE_STANDBY;
            SortingStateMachine_StartHoming(sm);
            return 0;
        }

        /* IDLE状态：停止运动后回零 */
        if (current_work_state == WORK_STATE_IDLE) {
            /* ===== 第三轮修正：先停止XY运动(兵底保护) ===== */
            Production_Motor_EmergencyStop();

            /* ===== 第四轮修正：清除急停恢复标志 ===== */
            Production_Motor_ClearResume();

            /* 设置暂停标志并启动回零 */
            sm->pause_pending = 1;
            sm->sys_state = SYS_STATE_STANDBY;
            SortingStateMachine_StartHoming(sm);
            return 0;
        }

        /* 其他状态(PICKUP/MOVE/PLACE/GETFOAM/COVER)：吸附中，设置标志等待完成 */
        sm->pause_pending = 1;
        /* 工作状态机会在完成后检查标志并回零 */
        return 0;
    }

    return 1;
}

/**
  * @brief  恢复工作
  * @note   RESUME 只服务 PAUSE -> RUNNING 这条窄链路。
  *         真正的 ESTOP 恢复入口仍然是 START，而不是这个函数。
  */
uint8_t SortingStateMachine_Resume(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1;
    }

    if (sm->sys_state == SYS_STATE_PAUSE) {
        sm->sys_state = SYS_STATE_RUNNING;
        if (Production_Motor_Resume() != 0U) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return 0;
        }
        Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
        return 0;
    }

    return 1;
}

/**
  * @brief  急停
  * @note   这是整文件里语义最重的入口之一。
  *         它不是简单“所有电机停掉”就完了，而是要现场裁决：
  *         - 当前有没有载荷
  *         - 当前样品还能不能回队列重追
  *         - Z 轴后续要不要 safe-raise
  *         - 正式 homing / 自动维护有没有被打断
  *         - 满框暂停上下文、sensor_triggered 是否要跨 ESTOP 保留
  */
void SortingStateMachine_EmergencyStop(SortingStateMachine_t* sm) {
    uint32_t now_tick;
    uint8_t pickup_without_payload;
    uint8_t track_move_retrack;
    uint8_t track_window_retrack;
    uint8_t retrack_requeued;
    uint8_t z_skip_motor_resume;
    uint8_t latch_deferred_pause;
    uint8_t preserve_zone_full_pause_context;
    uint8_t preserve_sensor_triggered;
    uint8_t xy_ref_interrupted;
    uint8_t formal_homing_interrupted;
    uint8_t auto_maint_interrupted;
    uint8_t place_restart_after_raise;
    uint8_t getfoam_restart_after_raise;
    uint8_t cover_restart_after_raise;
    uint8_t x_done_before_abort;
    uint8_t y_done_before_abort;

    if (sm == NULL) {
        return;
    }
    now_tick = osKernelGetTickCount();
    sm->homed = 0U;
    AbortRivalDeferredStateOnLower(sm);
    ClearRivalResumeGate(sm);
    pickup_without_payload = PickupCanRetrackAfterEstop(sm);
    track_move_retrack = TrackMoveInFlightCanRetrackAfterEstop(sm);
    track_window_retrack = TrackWindowCanRetrackAfterEstop(sm);
    retrack_requeued = 0U;
    z_skip_motor_resume = ZEstopShouldSkipMotorResume(sm);
    latch_deferred_pause = ShouldLatchDeferredPauseOnEstop(sm);
    preserve_zone_full_pause_context = ShouldPreserveZoneFullPauseContextOnEstop(sm);
    xy_ref_interrupted = (sm->xy_ref_active != 0U) ? 1U : 0U;
    formal_homing_interrupted = ((sm->sys_state == SYS_STATE_HOMING) ||
                                 (sm->xy_ref_mode == XY_REF_MODE_FORMAL_HOME) ||
                                 (sm->xy_ref_mode == XY_REF_MODE_CORNER_HOME)) ? 1U : 0U;
    preserve_sensor_triggered = (sm->sensor_triggered_motor_id != 0U &&
                                 (sm->pause_pending != 0U || formal_homing_interrupted)) ? 1U : 0U;
    auto_maint_interrupted = (sm->xy_ref_mode == XY_REF_MODE_AUTO_MAINT) ? 1U : 0U;
    place_restart_after_raise = PlaceDownstrokeShouldRestartAfterEstop(sm);
    getfoam_restart_after_raise = GetFoamDownstrokeShouldRestartAfterEstop(sm);
    cover_restart_after_raise = CoverDownstrokeShouldRestartAfterEstop(sm);
    x_done_before_abort = (sm->xy_ref_x_state == XY_REF_AXIS_DONE) ? 1U : 0U;
    y_done_before_abort = (sm->xy_ref_y_state == XY_REF_AXIS_DONE) ? 1U : 0U;

    /*
     * ESTOP语义：
     * 1. 已吸住载荷：保留现场，START后继续原步骤；
     * 2. PICKUP未吸住：样品仍在皮带上跑，不能原步骤续跑，回队列重追；
     * 3. TRACK等窗且XY已到位：当前样品回队列，恢复后重新追踪；
     * 4. 其他情况：保持当前最小现场，不引入额外回滚。
     */
    sm->estop_resume_safe_raise_pending = 0;
    sm->estop_resume_safe_raise_step = 0;
    sm->estop_restart_place_pending = 0;
    sm->estop_restart_getfoam_pending = 0;
    sm->estop_restart_cover_pending = 0;
    sm->estop_deferred_pause_pending = latch_deferred_pause;

    if (pickup_without_payload) {
        retrack_requeued = RequeueCurrentSampleForRetrack(sm, now_tick);
        if (retrack_requeued) {
            sm->estop_resume_safe_raise_pending = 1;
            sm->estop_resume_safe_raise_step = 0;
        }
    } else if (track_move_retrack) {
        retrack_requeued = RequeueCurrentSampleForRetrack(sm, now_tick);
    } else if (track_window_retrack) {
        retrack_requeued = RequeueCurrentSampleForRetrack(sm, now_tick);
    } else if (place_restart_after_raise) {
        sm->estop_restart_place_pending = 1U;
        sm->estop_resume_safe_raise_pending = 1U;
        sm->estop_resume_safe_raise_step = 0U;
    } else if (getfoam_restart_after_raise) {
        sm->estop_restart_getfoam_pending = 1U;
        sm->estop_resume_safe_raise_pending = 1U;
        sm->estop_resume_safe_raise_step = 0U;
    } else if (cover_restart_after_raise) {
        sm->estop_restart_cover_pending = 1U;
        sm->estop_resume_safe_raise_pending = 1U;
        sm->estop_resume_safe_raise_step = 0U;
    }

    sm->sys_state = SYS_STATE_ESTOP;
    Production_Motor_EmergencyStop();
    if (z_skip_motor_resume) {
        Production_Motor_ClearResumeAxis(MOTOR_AXIS_Z);
    }
    if (pickup_without_payload && retrack_requeued) {
        (void)Production_Motor_CancelZReferenceSearch();
        Production_Motor_ClearResume();
    } else if (place_restart_after_raise) {
        (void)Production_Motor_CancelZReferenceSearch();
        Production_Motor_ClearResumeAxis(MOTOR_AXIS_Z);
    } else if (getfoam_restart_after_raise) {
        (void)Production_Motor_CancelZReferenceSearch();
        Production_Motor_ClearResumeAxis(MOTOR_AXIS_Z);
    } else if (cover_restart_after_raise) {
        (void)Production_Motor_CancelZReferenceSearch();
        Production_Motor_ClearResumeAxis(MOTOR_AXIS_Z);
    } else if (retrack_requeued) {
        Production_Motor_ClearResume();
    }
    if (xy_ref_interrupted) {
        /* XY参考链被 ESTOP 打断后不能走普通 Resume：
         * 已完成的轴保留 DONE，未完成的轴打成 ABORTED；
         * 如果打断的是自动维护，再把 need_recalib 重新挂回去，等空闲后补校准。 */
        (void)Production_Motor_CancelXYReferenceSearch(MOTOR_AXIS_X);
        (void)Production_Motor_CancelXYReferenceSearch(MOTOR_AXIS_Y);
        Production_Motor_ClearResume();
        XYRefRestoreDefaultSpeeds();
        sm->xy_ref_active = 0U;
        sm->xy_ref_mode = XY_REF_MODE_NONE;
        sm->xy_ref_x_state = x_done_before_abort ? XY_REF_AXIS_DONE : XY_REF_AXIS_ABORTED;
        sm->xy_ref_y_state = y_done_before_abort ? XY_REF_AXIS_DONE : XY_REF_AXIS_ABORTED;
        /* 急停会把本轮 XY 参考链整体中止，所以 soft-home 观察窗时间戳也必须一起作废。 */
        sm->xy_ref_x_soft_home_settle_start_tick = 0U;
        sm->xy_ref_y_soft_home_settle_start_tick = 0U;
        sm->xy_ref_pending_abort_reason = auto_maint_interrupted ?
                                          XY_REF_ABORT_REASON_ESTOP :
                                          XY_REF_ABORT_REASON_NONE;
        if (auto_maint_interrupted) {
            if (!x_done_before_abort) {
                sm->xy_ref_x_need_recalib = 1U;
            }
            if (!y_done_before_abort) {
                sm->xy_ref_y_need_recalib = 1U;
            }
            sm->xy_ref_idle_armed_tick = 0U;
        }
        sm->homing_step = 0U;
    }
    if (formal_homing_interrupted) {
        /* 正式 HOMING 被急停打断后，恢复前必须完整重走一轮，
         * 不允许从半截补找状态继续拼，省得把参考链搞成四不像。 */
        (void)Production_Motor_CancelZReferenceSearch();
        Production_Motor_ClearResume();
        sm->formal_homing_restart_required = 1U;
    }

    if (!HasCapturedPayload(sm)) {
        VacuumOff();
        sm->vacuum_on = 0;
    }

    /* ===== 清除pending标志(避免干扰) ===== */
    sm->pause_pending = 0;
    sm->reset_pending = 0;
    sm->vertical_adjust_pending = 0;
    sm->vertical_adjust_step = 0;
    sm->vertical_adjust_motor_delta_mm = 0.0f;
    sm->vertical_adjust_start_tick = 0U;
    sm->axis_adjust_pending = 0U;
    sm->axis_adjust_step = 0U;
    sm->axis_adjust_axis = MOTOR_AXIS_X;
    sm->axis_adjust_delta_mm = 0.0f;
    sm->axis_adjust_start_tick = 0U;
    if (!preserve_sensor_triggered) {
        sm->sensor_triggered_motor_id = 0U;
    }
    if (!preserve_zone_full_pause_context) {
        ClearPauseContext(sm);
    }
    sm->reset_safe_raise_pending = 0;
    sm->reset_safe_raise_step = 0;

    Production_UART_SendSysState(sm->huart, (uint8_t)sm->sys_state, sm->homed, 0);
}

/**
  * @brief  复位
  * @note   RESET 的语义是“清掉当前故障现场，再走标准恢复链”，不是继续旧动作。
  *         所以这里会把当前样品、参考状态、调整状态、diag、pending 全部重清理一遍。
  */
uint8_t SortingStateMachine_Reset(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1;
    }

    if (sm->sys_state == SYS_STATE_ERROR || sm->sys_state == SYS_STATE_ESTOP) {
        ClearRivalResumeGate(sm);
        /* 关闭真空 */
        VacuumOff();
        sm->vacuum_on = 0;

        /* 丢弃故障现场正在处理的样品，避免复位后残留PROCESSING僵尸项 */
        if (sm->has_current_sample) {
            (void)RemoveCurrentSampleFromQueue(sm, NULL);
        }

        /* RESET 的口径是“清掉当前故障现场，然后重新走标准回零”。
         * 这里故意做重清理，宁可啰嗦，也别把上一轮故障链的 pending/diag/校准状态带过去。 */
        sm->work_state = WORK_STATE_IDLE;
        ClearCurrentSampleContext(sm);
        sm->last_error = ERROR_NONE;
        sm->z_ref_last_fault_reason = Z_REF_FAULT_NONE;
        sm->z_ref_last_fault_tick = 0U;
        Production_Motor_SetZReferenceFaultReason(Z_REF_FAULT_NONE);
        Production_Motor_ClearXYLimitFault();
        ClearFaultDetailSnapshot(sm);

        /* 重置所有步骤计数器 */
        ResetWorkSteps(sm);

        /* 设置复位待处理标志 */
        sm->reset_pending = 1;

        /* 清除pause_pending(避免干扰) */
        sm->pause_pending = 0;
        sm->estop_deferred_pause_pending = 0;
        ClearPauseContext(sm);
        sm->vertical_adjust_pending = 0;
        sm->vertical_adjust_step = 0;
        sm->vertical_adjust_motor_delta_mm = 0.0f;
        sm->vertical_adjust_start_tick = 0U;
        sm->axis_adjust_pending = 0U;
        sm->axis_adjust_step = 0U;
        sm->axis_adjust_axis = MOTOR_AXIS_X;
        sm->axis_adjust_delta_mm = 0.0f;
        sm->axis_adjust_start_tick = 0U;
        (void)Production_Motor_CancelZReferenceSearch();
        sm->xy_ref_active = 0U;
        sm->xy_ref_mode = XY_REF_MODE_NONE;
        sm->xy_ref_x_state = XY_REF_AXIS_IDLE;
        sm->xy_ref_y_state = XY_REF_AXIS_IDLE;
        sm->xy_ref_x_need_recalib = 0U;
        sm->xy_ref_y_need_recalib = 0U;
        sm->xy_ref_x_refine_from_positive = 1U;
        sm->xy_ref_y_refine_from_positive = 1U;
        /* RESET 的目标是“清现场再重走正式回零”，
         * 所以前一轮 soft-home 观察窗无论跑到哪一步，都不能带进 RESET 之后的新链路。 */
        sm->xy_ref_x_soft_home_settle_start_tick = 0U;
        sm->xy_ref_y_soft_home_settle_start_tick = 0U;
        sm->xy_ref_processed_count_since_last_success = 0U;
        sm->xy_ref_idle_armed_tick = 0U;
        sm->xy_ref_pending_abort_reason = XY_REF_ABORT_REASON_NONE;
        XYRefRestoreDefaultSpeeds();
        SortingStateMachine_ClearXYReferenceDiag(sm);
        sm->sensor_triggered_motor_id = 0U;
        sm->homing_complete_delay_start_tick = 0U;
        sm->formal_homing_restart_required = 0;
        sm->estop_resume_safe_raise_pending = 0;
        sm->estop_resume_safe_raise_step = 0;
        sm->estop_restart_place_pending = 0;
        sm->estop_restart_getfoam_pending = 0;
        sm->estop_restart_cover_pending = 0;

        /* 切换到STANDBY以便回零 */
        sm->sys_state = SYS_STATE_STANDBY;

        if (ShouldUseManualConfirmReset(sm)) {
            sm->reset_safe_raise_pending = 0U;
            sm->reset_safe_raise_step = 0U;
            return TryManualConfirmReset(sm);
        }

        sm->reset_safe_raise_pending = 1;
        sm->reset_safe_raise_step = 0;

        /* 启动回零 */
        SortingStateMachine_StartHoming(sm);

        /* 回零完成后会检查reset_pending并上报0xBB */
        return 0;
    }

    return 1;
}

/**
  * @brief  开始回零
  * @note   这里只负责把 sys_state 切到 HOMING 并把 homing_step 归零，
  *         真正的 XY/Z 推进逻辑统一放在 SortingStateMachine_Run() 的 HOMING 分支。
  */
uint8_t SortingStateMachine_StartHoming(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 1;
    }

    if (sm->sys_state == SYS_STATE_STANDBY) {
        sm->formal_homing_restart_required = 0U;
        sm->homing_step = 0U;
        sm->homing_complete_delay_start_tick = 0U;
        sm->sys_state = SYS_STATE_HOMING;
        return 0;
    }

    return 1;
}

/**
  * @brief  强制进入锁定故障
  * @note   给 SafetyMonitor 或其他辅助路径一个统一入口，
  *         避免外部模块各自手改 sys_state / fault snapshot。
  */
void SortingStateMachine_ForceFault(SortingStateMachine_t* sm, ErrorCode_t error) {
    if (sm == NULL) {
        return;
    }

    EnterLatchedFault(sm, error);
}

void SortingStateMachine_ClearXYReferenceDiag(SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return;
    }

    /* 诊断信息按“一轮参考链”维度记录，新的正式回零/自动维护开始前必须先清空。 */
    sm->xy_ref_last_diag_reason = XY_REF_DIAG_NONE;
    sm->xy_ref_last_diag_axis = MOTOR_AXIS_MAX;
    sm->xy_ref_last_diag_tick = 0U;
}

void SortingStateMachine_RecordXYReferenceDiag(SortingStateMachine_t* sm,
                                               MotorAxis_t axis,
                                               XYRefDiagReason_t reason) {
    if (sm == NULL) {
        return;
    }

    /* 只保留最近一次诊断，目的是给上位机/现场调试一个最直接的失败原因，
     * 不在下位机这里维护复杂历史。 */
    sm->xy_ref_last_diag_reason = (uint8_t)reason;
    sm->xy_ref_last_diag_axis = (axis < MOTOR_AXIS_MAX) ? (uint8_t)axis : (uint8_t)MOTOR_AXIS_MAX;
    sm->xy_ref_last_diag_tick = osKernelGetTickCount();
}

/**
  * @brief  判断某个 XY 参考高电平在当前上下文里是否合法
  * @note   这个函数主要给 SafetyMonitor 做“输入关系仲裁”：
  *         不是单纯引脚高就合法，而是要结合当前参考链阶段和软件坐标一起判断。
  */
uint8_t SortingStateMachine_IsXYReferenceLevelLegal(const SortingStateMachine_t* sm,
                                                    MotorAxis_t axis) {
    const uint8_t* axis_state;
    float current_pos = 0.0f;

    if (sm == NULL) {
        return 0U;
    }

    if (axis != MOTOR_AXIS_X && axis != MOTOR_AXIS_Y) {
        return 0U;
    }

    /* 这个判断专门给 SafetyMonitor 用：
     * 当 X/Y 两路同时高电平时，不是一刀切全判故障，而是结合当前轴状态决定是否合法。 */
    if (!sm->xy_ref_active) {
        return 0U;
    }

    axis_state = (axis == MOTOR_AXIS_X) ? &sm->xy_ref_x_state : &sm->xy_ref_y_state;
    if (*axis_state == XY_REF_AXIS_SOFT_HOME) {
        Production_Motor_GetPosition(axis, &current_pos);
        return (fabsf(current_pos) <= XY_REF_NEAR_ZERO_TOLERANCE_MM) ? 1U : 0U;
    }

    if (*axis_state == XY_REF_AXIS_SLOW_SEARCH) {
        return 1U;
    }

    if (*axis_state == XY_REF_AXIS_DONE) {
        Production_Motor_GetPosition(axis, &current_pos);
        return (fabsf(current_pos) <= XY_REF_NEAR_ZERO_TOLERANCE_MM) ? 1U : 0U;
    }

    return 0U;
}

/**
  * @brief  处理手动垂直调整过程中命中的 Z 参考事件
  * @note   手调 Z 时，参考点命中会直接决定怎么收尾：
  *         - 上参考且方向合法：可直接以上参考真值收口
  *         - 下参考且方向合法：切到“再回上参考”的后半链
  *         - 方向不对：立刻转位置故障
  */
void SortingStateMachine_HandleVerticalAdjustReferenceHit(SortingStateMachine_t* sm, uint16_t gpio_pin) {
    if (sm == NULL || !sm->vertical_adjust_pending) {
        return;
    }

    /* 手动垂直调整不是“撞到哪个参考都算帮你收口”。
     * 它的步骤语义其实分两段：
     * 1. step0-2: 执行用户请求的相对位移
     * 2. step3-5: 若途中确认到下参考，则再强制回上参考，最终以上参考安全位收口
     * 所以参考事件虽然允许直接改写软件真值，但方向和所处阶段必须对得上。 */
    if (gpio_pin == Z_REF_UPPER_Pin) {
        if (sm->vertical_adjust_motor_delta_mm > 0.0f) {
            Production_Motor_SetZReferenceFaultReason(Z_REF_FAULT_MANUAL_UPPER_WRONG_DIR);
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }
        (void)Production_Motor_FinalizeZReferencePosition(Z_REFERENCE_UPPER_MM);
        sm->vertical_adjust_pending = 0U;
        sm->vertical_adjust_step = 0U;
        sm->vertical_adjust_motor_delta_mm = 0.0f;
        sm->vertical_adjust_start_tick = 0U;
        return;
    }

    if (gpio_pin == Z_REF_LOWER_Pin) {
        if (sm->vertical_adjust_motor_delta_mm < 0.0f ||
            sm->vertical_adjust_step >= 3U) {
            Production_Motor_SetZReferenceFaultReason(Z_REF_FAULT_MANUAL_LOWER_WRONG_DIR);
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }
        (void)Production_Motor_FinalizeZReferencePosition(Z_REFERENCE_LOWER_MM);
        sm->vertical_adjust_step = 3U;
    }
}

/*
 * ============================= 对外查询 / 参数入口 ==========================
 *
 * 这一段是给其他模块读状态、写运行参数的轻量接口：
 * - 读系统状态、工作状态、队列深度、错误码
 * - 写皮带速度、相机偏移、Z 下抓时间
 *
 * 这些接口不直接推进动作，只是更新状态机运行所需的配置或查询当前快照。
 * ========================================================================
 */

/**
  * @brief  获取当前系统状态
  */
SystemState_t SortingStateMachine_GetSystemState(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return SYS_STATE_ERROR;
    }
    return sm->sys_state;
}

/**
  * @brief  获取当前工作状态
  */
WorkState_t SortingStateMachine_GetWorkState(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return WORK_STATE_IDLE;
    }
    return sm->work_state;
}

/**
  * @brief  获取队列中样品数量
  */
uint8_t SortingStateMachine_GetQueueCount(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return 0;
    }
    return SampleQueue_GetCount(&sm->sample_queue);
}

/**
  * @brief  获取最后一个错误码
  */
ErrorCode_t SortingStateMachine_GetLastError(const SortingStateMachine_t* sm) {
    if (sm == NULL) {
        return ERROR_NONE;
    }
    return sm->last_error;
}

/**
  * @brief  设置传送带速度
  */
void SortingStateMachine_SetConveyorSpeed(SortingStateMachine_t* sm, float speed) {
    if (sm == NULL) {
        return;
    }

    if (speed < MIN_CONVEYOR_SPEED || speed > MAX_CONVEYOR_SPEED) {
        return;
    }

    sm->pending_conveyor_speed_mm_s = speed;
    sm->conveyor_speed_update_pending = 1;
}

/**
  * @brief  设置摄像头偏移量
  */
void SortingStateMachine_SetCameraOffset(SortingStateMachine_t* sm, float offset_mm) {
    (void)sm;
    Intercept_SetCameraOffset(offset_mm);
}

/**
  * @brief  设置Z轴下降时间
  */
void SortingStateMachine_SetZDescentTime(SortingStateMachine_t* sm, uint16_t time_ms) {
    (void)sm;
    Intercept_SetZDescentTimeMs(time_ms);
}

/**
  * @brief  获取Z轴下降时间
  */
uint16_t SortingStateMachine_GetZDescentTime(const SortingStateMachine_t* sm) {
    (void)sm;
    return Intercept_GetZDescentTimeMs();
}

/*
 * ============================= 主工作状态实现 ===============================
 *
 * 下面这几段才是设备真正“干活”的部分：
 * - IDLE 负责挑样品、处理 pause 收尾、跑自动维护
 * - TRACK 负责追样、算拦截、等下抓窗口
 * - PICKUP/MOVE/PLACE/GETFOAM/COVER 负责一颗样品的完整工艺链
 *
 * 读这几段时脑子里最好一直记着：
 * - XY 基本只做平面搬运
 * - Z 的上下参考收口由 production_motor 负责
 * - 样品完成/失败收账尽量统一走 CompleteCurrentSampleAndHandlePause()/AbortCurrentSample()
 * ========================================================================
 */

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  空闲状态 - 等待样品数据
  * @note   IDLE 不只是“什么都不干”。
  *         pause 收尾、自动 XY 维护、选下一颗样品，都是在这个状态里编排的。
  */
static void State_Idle(SortingStateMachine_t* sm) {
    uint32_t now_tick;
    uint8_t queue_count;
    uint8_t index;

    /* ===== 兵底检查：pause_pending标志 ===== */
    if (sm->pause_pending) {
        /* 有暂停请求(可能从异常路径来)，执行回零 */

        /* ===== 第三轮修正：先停止XY运动 ===== */
        Production_Motor_EmergencyStop();

        /* ===== 第四轮修正：清除急停恢复标志 ===== */
        Production_Motor_ClearResume();

        /* 关闭真空(安全措施) */
        if (sm->vacuum_on) {
            VacuumOff();
            sm->vacuum_on = 0;
        }

        /* 确保工作状态为IDLE */
        sm->work_state = WORK_STATE_IDLE;
        ClearCurrentSampleContext(sm);

        /* 切换到STANDBY以便回零 */
        sm->sys_state = SYS_STATE_STANDBY;

        /* 启动回零 */
        SortingStateMachine_StartHoming(sm);

        /* pause_pending会在回零完成后清除 */
        return;
    }

    now_tick = osKernelGetTickCount();
    queue_count = SampleQueue_GetCount(&sm->sample_queue);

    if (sm->xy_ref_mode == XY_REF_MODE_AUTO_MAINT) {
        if (queue_count != 0U) {
            if (XYRefFormalHomeCompleted(sm)) {
                XYRefFinalizeSuccess(sm, now_tick);
            } else {
                XYRefAbortAutoMaint(sm, XY_REF_ABORT_REASON_SAMPLE);
            }
        } else if (sm->xy_ref_active) {
            if (!XYRefAdvanceFormalHomeAxis(sm, MOTOR_AXIS_X) ||
                !XYRefAdvanceFormalHomeAxis(sm, MOTOR_AXIS_Y)) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }

            if (XYRefFormalHomeCompleted(sm)) {
                XYRefFinalizeSuccess(sm, now_tick);
            }
            return;
        } else {
            sm->xy_ref_mode = XY_REF_MODE_NONE;
        }
    }

    if (queue_count == 0U) {
        if (sm->xy_ref_idle_armed_tick == 0U) {
            sm->xy_ref_idle_armed_tick = now_tick;
        }

        if (((now_tick - sm->xy_ref_idle_armed_tick) >= (XY_REF_IDLE_ARM_MS)) &&
            XYRefShouldStartAutoMaint(sm, now_tick)) {
            if (!XYRefStartAutoMaint(sm)) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }

            if (XYRefFormalHomeCompleted(sm)) {
                XYRefFinalizeSuccess(sm, now_tick);
            }
            return;
        }
    } else {
        sm->xy_ref_idle_armed_tick = 0U;
    }

    /* ===== 原有的IDLE逻辑 ===== */
    /* 检查队列中是否有可处理的样品 */
    index = SampleQueue_FindNextSample(&sm->sample_queue,
                                       Intercept_GetConveyorSpeed(),
                                       now_tick);

    if (index == 0xFF) {
        /* 没有可处理的样品 */
        return;
    }

    /* 获取样品数据 */
    if (SampleQueue_PeekAt(&sm->sample_queue, index, &sm->current_sample) != 0) {
        return;
    }

    /* 标记样品为处理中 */
    SampleQueue_UpdateStatus(&sm->sample_queue, index, SAMPLE_STATUS_PROCESSING);
    sm->has_current_sample = 1;
    sm->current_sample_timestamp = sm->current_sample.timestamp_ms;  /* 保存时间戳用于查找 */
    sm->current_sample_sequence = sm->current_sample.sequence_number; /* 保存序列号用于查找 */

    /* 进入追踪状态 */
    EnterState(sm, WORK_STATE_TRACK);
}

/**
  * @brief  追踪状态 - 计算并移动到拦截位置
  * @note   TRACK 被刻意拆成“两段式”：
  *         先发一次拦截计划，再在等待窗口里按需要受控重规划，
  *         而不是每个周期都暴力重算 + 重发 XY。
  */
static void State_Track(SortingStateMachine_t* sm) {
    /* 获取当前位置 */
    float current_x, current_y;
    uint32_t current_time_ms;
    float sample_current_y;
    float target_y;
    uint32_t pickup_lead_time_ms;

    Production_Motor_GetPosition(MOTOR_AXIS_X, &current_x);
    Production_Motor_GetPosition(MOTOR_AXIS_Y, &current_y);

    if (sm->track_step == TRACK_STEP_PLAN_AND_MOVE) {
        /* 只在进入TRACK时计算一次拦截点，避免运动过程中用旧坐标反复重算 */
        uint8_t result = Intercept_Calculate(&sm->current_sample,
                                              osKernelGetTickCount(),
                                              current_x,
                                              current_y,
                                              &sm->intercept_plan);

        if (result != 0 || !sm->intercept_plan.reachable) {
            AbortCurrentSample(sm, ERROR_INTERCEPT_FAIL, 2);
            return;
        }

        /*
         * TRACK动态超时：
         * 使用当前候选拦截点ETA + 吸附提前量 + 额外缓冲，避免低速传送带场景下
         * 还没等到样品进入抓取窗口就被固定10秒超时提前判死。
         */
        UpdateTrackTimeout(sm, sm->intercept_plan.eta_ms);
        sm->track_last_plan_tick_ms = osKernelGetTickCount();
        sm->track_replan_pending = 0;

        /* 移动到拦截点（XY平面） */
        float dx = (float)sm->intercept_plan.intercept_x - current_x;
        float dy = (float)sm->intercept_plan.intercept_y - current_y;
        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        if (need_x || need_y) {
            Motor_Status_t sx = need_x ? Production_Motor_MoveRelative(MOTOR_AXIS_X, dx) : MOTOR_OK;
            Motor_Status_t sy = need_y ? Production_Motor_MoveRelative(MOTOR_AXIS_Y, dy) : MOTOR_OK;

            if (sx == MOTOR_BUSY || sy == MOTOR_BUSY) {
                return;
            }

            if (sx != MOTOR_OK || sy != MOTOR_OK) {
                AbortCurrentSample(sm, ERROR_POSITION_INVALID, 2);
                return;
            }
        }

        sm->track_step = TRACK_STEP_WAIT_SAMPLE;
    }

    /* 第一步只负责发起XY移动，后续统一走等待逻辑 */
    if (!Production_Motor_WaitMultiAxis(MOTOR_DONE_XY)) {
        return;
    }

    current_time_ms = osKernelGetTickCount();
    Intercept_AdvanceSampleToTime(&sm->current_sample,
                                  Intercept_GetConveyorSpeed(),
                                  current_time_ms);

    if (TryReplanTrack(sm, current_x, current_y, current_time_ms)) {
        return;
    }

    target_y = (float)sm->intercept_plan.intercept_y;
    sample_current_y = Intercept_GetSampleCurrentY(&sm->current_sample, current_time_ms);

    /* 样品已经离开分拣区域，直接放弃 */
    if (Intercept_ShouldDiscard(sample_current_y)) {
        AbortCurrentSample(sm, ERROR_SAMPLE_LOST, 2);
        return;
    }

    /* XY到位时样品已跑过拦截点，说明错过下压窗口（流向Y-→Y+：跑过 = y > target_y） */
    if (sample_current_y > target_y) {
        AbortCurrentSample(sm, ERROR_INTERCEPT_FAIL, 2);
        return;
    }

    sm->intercept_plan.eta_ms = Intercept_CalculateSampleArrivalTime(
        &sm->current_sample,
        current_time_ms,
        target_y
    );

    pickup_lead_time_ms = (uint32_t)Intercept_GetZDescentTimeMs();

    if (sm->intercept_plan.eta_ms <= pickup_lead_time_ms) {
        EnterState(sm, WORK_STATE_PICKUP);
    }
}

/**
  * @brief  吸附状态 - Z轴下降，电磁阀吸附
  * @note   方案B：回零后Z在上位，固定下降 PICKUP_FIXED_DESCENT_MM 到传送带取物料，
  *         取完后固定上升同样距离回到安全位。不再使用参考点搜索。
  */
static void State_Pickup(SortingStateMachine_t* sm) {

    if (sm->pickup_step == 0) {
        /* 准备Z轴 */
        Motor_Status_t st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->pickup_step = 1;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->pickup_step == 1) {
        /* 等待Z轴准备 → 固定距离下降（冒烟版坐标系：正=下降） */
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            Motor_Status_t st = Production_Motor_MoveRelative(MOTOR_AXIS_Z, PICKUP_FIXED_DESCENT_MM);
            if (st == MOTOR_OK) {
                sm->pickup_step = 2;
            } else if (st == MOTOR_BUSY) {
                /* 轴还在忙，等下一轮 */
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->pickup_step == 2) {
        /* 等待Z轴下降到位 → 开启真空 */
        if (Production_Motor_WaitMultiAxis(MOTOR_DONE_Z)) {
            VacuumOn();
            sm->vacuum_on = 1;
            sm->state_enter_time = osKernelGetTickCount();
            sm->pickup_step = 3;
        }
    } else if (sm->pickup_step == 3) {
        /* 等待真空稳定 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= VACUUM_SUCTION_DELAY_MS) {
            Motor_Status_t st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->pickup_step = 4;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->pickup_step == 4) {
        /* 等待Z轴准备 → 固定距离上升回安全位（负=上升） */
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            Motor_Status_t st = Production_Motor_MoveRelative(MOTOR_AXIS_Z, -PICKUP_FIXED_DESCENT_MM);
            if (st == MOTOR_OK) {
                sm->pickup_step = 5;
            } else if (st == MOTOR_BUSY) {
                /* 轴还在忙，等下一轮 */
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->pickup_step == 5) {
        /* 等待Z轴上升到位 → 进入移动状态 */
        if (Production_Motor_WaitMultiAxis(MOTOR_DONE_Z)) {
            /* 复位步骤，进入移动状态 */
            sm->pickup_step = 0;

            /* 动态区域规划：根据物料尺寸分配放置位置 */
            DynamicZonePlanner_GetOrAllocate(
                sm->current_sample.zone_id,
                sm->current_sample.length_x,
                sm->current_sample.width_y,
                &sm->target_zone_x,
                &sm->target_zone_y);
            sm->target_zone_id = sm->current_sample.zone_id;

            EnterState(sm, WORK_STATE_MOVE);
        }
    }
}

/**
  * @brief  移动状态 - 移动到目标区域
  * @note   MOVE 故意只管 XY 平面搬运，不夹带任何 Z 工艺动作。
  *         这样 PLACE/GETFOAM/COVER 都能默认“进入时 Z 已在安全上位”。
  */
static void State_Move(SortingStateMachine_t* sm) {
    if (sm->move_step == 0) {
        /* step 0: 计算并发送XY移动命令（只执行一次） */
        float current_x, current_y;
        Production_Motor_GetPosition(MOTOR_AXIS_X, &current_x);
        Production_Motor_GetPosition(MOTOR_AXIS_Y, &current_y);

        float dx = sm->target_zone_x - current_x;
        float dy = sm->target_zone_y - current_y;

        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        if (!need_x && !need_y) {
            /* 已在目标位置，电机无需移动，记录时间后进入稳定等待 */
            sm->move_settle_tick = osKernelGetTickCount();
            sm->move_step = 3;
            return;
        }

        Motor_Status_t sx = need_x ? Production_Motor_MoveRelative(MOTOR_AXIS_X, dx) : MOTOR_OK;
        Motor_Status_t sy = need_y ? Production_Motor_MoveRelative(MOTOR_AXIS_Y, dy) : MOTOR_OK;

        if (sx == MOTOR_BUSY || sy == MOTOR_BUSY) {
            return;
        }

        if (sx != MOTOR_OK || sy != MOTOR_OK) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }

        sm->move_step = 1;
    } else if (sm->move_step == 1) {
        /* step 1: 等待XY轴到位 */
        if (Production_Motor_WaitMultiAxis(MOTOR_DONE_XY)) {
            /* XY到位后记录稳定起始时间，进入稳定等待 */
            sm->move_settle_tick = osKernelGetTickCount();
            sm->move_step = 2;
        }
    } else if (sm->move_step == 2) {
        /* step 2: 等待电机机械振动收敛后，发Modbus读取请求 */
        uint32_t elapsed = osKernelGetTickCount() - sm->move_settle_tick;
        if (elapsed >= (MOVE_SETTLE_DELAY_MS)) {
            /* 电机已稳定，发起Modbus测距读取 */
            Modbus_Sensor_StartRead();
            /* 进入放置状态 */
            EnterState(sm, WORK_STATE_PLACE);
        }
    } else if (sm->move_step == 3) {
        /* step 3: XY无需移动时，等待传感器稳定后发起读取 */
        uint32_t elapsed = osKernelGetTickCount() - sm->move_settle_tick;
        if (elapsed >= MODBUS_SENSOR_STABLE_DELAY_MS) {
            Modbus_Sensor_StartRead();
            EnterState(sm, WORK_STATE_PLACE);
        }
    }
}

/**
  * @brief  根据 Modbus 测距值计算 Z 轴放置下降距离
  * @param  sensor_distance_mm: 传感器读数 (mm)
  * @retval 计算后的 Z 轴相对下降距离 (mm)，已做安全限幅
  */
static float CalculatePlaceZDescent(uint16_t sensor_distance_mm)
{
    /* 先减去传感器安装高度偏移，再应用PLACE偏移 */
    float actual_distance = (float)sensor_distance_mm - SENSOR_HEIGHT_OFFSET_MM;
    float descent_mm = actual_distance + MODBUS_Z_DESCENT_OFFSET_MM;

    if (descent_mm < MODBUS_Z_DESCENT_MIN_MM) {
        descent_mm = MODBUS_Z_DESCENT_MIN_MM;
    }

    return descent_mm;
}

/**
  * @brief  放置状态 - Z轴下降，释放样品
  * @note   侧链升降平台已移除，Z 轴下降距离由 Modbus 测距传感器动态决定。
  *         流程：准备Z轴 → 读取Modbus测距 → 按测距值相对下降 → 释放真空 → 回上位。
  */
static void State_Place(SortingStateMachine_t* sm) {

    if (sm->place_step == 0) {
        /* 准备Z轴（使能+等刹车松开） */
        sm->place_z_descent_mm = 0.0f;
        sm->place_modbus_start_tick = 0;
        Motor_Status_t st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->place_step = 1;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->place_step == 1) {
        /* 等待Z轴准备 */
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            /* Z轴已在上位就绪，检查 Modbus 测距数据状态。
             * State_Move 中已在 XY 稳定后提前发起读取，通常到这里数据已就绪。 */
            ModbusSensorState_t sensor_state = Modbus_Sensor_GetState();
            if (sensor_state == MODBUS_SENSOR_DONE) {
                uint16_t distance_mm = Modbus_Sensor_GetDistance();
                sm->place_z_descent_mm = CalculatePlaceZDescent(distance_mm);
                sm->place_step = 3;
            } else if (sensor_state == MODBUS_SENSOR_IDLE ||
                       sensor_state == MODBUS_SENSOR_TIMEOUT ||
                       sensor_state == MODBUS_SENSOR_CRC_ERROR) {
                /* 未在读或上次失败，记录时间后进入稳定等待 */
                sm->place_modbus_start_tick = osKernelGetTickCount();
                sm->place_step = 10;  /* 进入稳定等待步骤 */
            } else {
                /* 正在等待响应，进入轮询步骤 */
                sm->place_modbus_start_tick = osKernelGetTickCount();
                sm->place_step = 2;
            }
        }
    } else if (sm->place_step == 2) {
        /* 轮询 Modbus 测距结果 */
        Modbus_Sensor_Poll();
        ModbusSensorState_t sensor_state = Modbus_Sensor_GetState();
        if (sensor_state == MODBUS_SENSOR_DONE) {
            uint16_t distance_mm = Modbus_Sensor_GetDistance();
            sm->place_z_descent_mm = CalculatePlaceZDescent(distance_mm);
            sm->place_step = 3;
        } else if (sensor_state == MODBUS_SENSOR_TIMEOUT ||
                   sensor_state == MODBUS_SENSOR_CRC_ERROR) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        } else {
            /* 仍在等待，检查超时 */
            uint32_t elapsed = osKernelGetTickCount() - sm->place_modbus_start_tick;
            if (elapsed >= MODBUS_Z_READ_TIMEOUT_MS) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->place_step == 3) {
        /* 根据测距值下发 Z 轴相对下降运动
         * 侧链升降平台已移除，改为由主控根据传感器动态决定下降距离。 */
        if (Production_Motor_MoveRelative(MOTOR_AXIS_Z, sm->place_z_descent_mm) == MOTOR_OK) {
            sm->place_step = 4;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->place_step == 4) {
        /* 等待Z轴到位 */
        if (Production_Motor_WaitMultiAxis(MOTOR_DONE_Z)) {
            /* 关闭真空 */
            VacuumOff();
            sm->vacuum_on = 0;
            sm->state_enter_time = osKernelGetTickCount();
            sm->place_step = 5;
        }
    } else if (sm->place_step == 5) {
        /* 等待释放稳定 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= VACUUM_RELEASE_DELAY_MS) {
            /* 保存样品放置位置（用于覆盖海绵膜） */
            sm->sample_place_x = sm->target_zone_x;
            sm->sample_place_y = sm->target_zone_y;
            Motor_Status_t st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->place_step = 6;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->place_step == 6) {
        /* 等待Z轴准备 */
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            if (Production_Motor_MoveZToUpperReferenceFormalCreep() == MOTOR_OK) {
                sm->place_step = 7;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->place_step == 7) {
        /* 等待Z轴到位 */
        ZReferenceProgress_t z_progress = Production_Motor_AdvanceZReferenceMove();
        uint8_t z_state = (z_progress == Z_REF_PROGRESS_DONE) ? 2U :
                          (z_progress == Z_REF_PROGRESS_FAULT) ? 0U : 1U;
        if (z_state == 0U) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }
        if (z_state == 2U) {
            /* 保存本次PLACE的下降距离，供后续COVER复用，避免重复测距 */
            sm->sample_place_z_descent_mm = sm->place_z_descent_mm;
            /* 复位步骤 */
            sm->place_step = 0;

            if (ShouldSkipFoamFlowOnZoneFull(sm)) {
                CompleteCurrentSampleAndHandlePause(sm);
                return;
            }

            /* 珍珠棉位置固定（拐角处），直接使用常量 */
            sm->foam_zone_x = FOAM_ZONE_X;
            sm->foam_zone_y = FOAM_ZONE_Y;

            EnterState(sm, WORK_STATE_GETFOAM);
        }
    } else if (sm->place_step == 10) {
        /* 传感器稳定等待：重新发起读取前需等待传感器稳定 */
        uint32_t elapsed = osKernelGetTickCount() - sm->place_modbus_start_tick;
        if (elapsed >= MODBUS_SENSOR_STABLE_DELAY_MS) {
            Modbus_Sensor_StartRead();
            sm->place_step = 2;
        }
    }
}

/**
  * @brief  取膜状态 - 移动到海绵膜区，吸附
  * @note   Z轴控制已改为 Modbus 测距传感器方案：
  *         - 下降距离 = 测距值（无偏移，全量下降到传感器位置）
  *         - 上升同样距离回到安全位
  *         - 已移除珍珠棉区补偿命令
  *         GETFOAM 和 PICKUP 结构相似，但多了“样品区满框可直接跳过”的业务短路口。
  *         这个短路只允许发生在尚未下压取膜的前半段，避免半路放飞机构现场。
  */
static void State_GetFoam(SortingStateMachine_t* sm) {
    if (sm->getfoam_step <= 1U && ShouldSkipFoamFlowOnZoneFull(sm)) {
        /* GETFOAM 前半段尚未下压取膜，可直接停掉残余运动后走完成收尾。 */
        Production_Motor_EmergencyStop();
        Production_Motor_ClearResume();
        CompleteCurrentSampleAndHandlePause(sm);
        return;
    }

    if (sm->getfoam_step == 0) {
        /* 移动到海绵膜区 */
        float current_x, current_y;
        Production_Motor_GetPosition(MOTOR_AXIS_X, &current_x);
        Production_Motor_GetPosition(MOTOR_AXIS_Y, &current_y);

        float dx = sm->foam_zone_x - current_x;
        float dy = sm->foam_zone_y - current_y;
        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        if (!need_x && !need_y) {
            sm->getfoam_step = 1;
        } else {
            Motor_Status_t sx = need_x ? Production_Motor_MoveRelative(MOTOR_AXIS_X, dx) : MOTOR_OK;
            Motor_Status_t sy = need_y ? Production_Motor_MoveRelative(MOTOR_AXIS_Y, dy) : MOTOR_OK;

            if (sx == MOTOR_BUSY || sy == MOTOR_BUSY) {
                return;
            }

            if (sx != MOTOR_OK || sy != MOTOR_OK) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }

            sm->getfoam_step = 1;
        }
    } else if (sm->getfoam_step == 1) {
        /* 等待XY轴到位，准备Z轴 */
        if (Production_Motor_WaitMultiAxis(MOTOR_DONE_XY)) {
            /* 准备Z轴 */
            sm->getfoam_z_descent_mm = 0.0f;
            sm->getfoam_modbus_start_tick = 0;
            Motor_Status_t st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->getfoam_step = 2;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->getfoam_step == 2) {
        /* 等待Z轴准备，记录时间后进入传感器稳定等待 */
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            sm->getfoam_modbus_start_tick = osKernelGetTickCount();
            sm->getfoam_step = 9;  /* 进入稳定等待步骤 */
        }
    } else if (sm->getfoam_step == 9) {
        /* 传感器稳定等待：等待传感器稳定后发起读取 */
        uint32_t elapsed = osKernelGetTickCount() - sm->getfoam_modbus_start_tick;
        if (elapsed >= MODBUS_SENSOR_STABLE_DELAY_MS) {
            Modbus_Sensor_StartRead();
            sm->getfoam_step = 3;
        }
    } else if (sm->getfoam_step == 3) {
        /* 轮询 Modbus 测距结果 */
        Modbus_Sensor_Poll();
        ModbusSensorState_t sensor_state = Modbus_Sensor_GetState();
        if (sensor_state == MODBUS_SENSOR_DONE) {
            uint16_t distance_mm = Modbus_Sensor_GetDistance();
            /* GETFOAM: 下降距离 = 测距值 - 传感器安装高度偏移 */
            sm->getfoam_z_descent_mm = (float)distance_mm - SENSOR_HEIGHT_OFFSET_MM;
            if (sm->getfoam_z_descent_mm < MODBUS_Z_DESCENT_MIN_MM) {
                sm->getfoam_z_descent_mm = MODBUS_Z_DESCENT_MIN_MM;
            }
            sm->getfoam_step = 4;
        } else if (sensor_state == MODBUS_SENSOR_TIMEOUT ||
                   sensor_state == MODBUS_SENSOR_CRC_ERROR) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        } else {
            /* 仍在等待，检查超时 */
            uint32_t elapsed = osKernelGetTickCount() - sm->getfoam_modbus_start_tick;
            if (elapsed >= MODBUS_Z_READ_TIMEOUT_MS) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->getfoam_step == 4) {
        /* 根据测距值下降 Z 轴（正=下降） */
        if (Production_Motor_MoveRelative(MOTOR_AXIS_Z, sm->getfoam_z_descent_mm) == MOTOR_OK) {
            sm->getfoam_step = 5;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->getfoam_step == 5) {
        /* 等待Z轴到位，开启真空 */
        if (Production_Motor_WaitMultiAxis(MOTOR_DONE_Z)) {
            VacuumOn();
            sm->vacuum_on = 1;
            sm->state_enter_time = osKernelGetTickCount();
            sm->getfoam_step = 6;
        }
    } else if (sm->getfoam_step == 6) {
        /* 等待真空稳定 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= VACUUM_SUCTION_DELAY_MS) {
            Motor_Status_t st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->getfoam_step = 7;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->getfoam_step == 7) {
        /* 等待Z轴准备 */
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            /* 上升同样距离回到安全位（负=上升） */
            if (Production_Motor_MoveRelative(MOTOR_AXIS_Z, -sm->getfoam_z_descent_mm) == MOTOR_OK) {
                sm->getfoam_step = 8;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->getfoam_step == 8) {
        /* 等待Z轴到位，进入覆盖状态 */
        if (Production_Motor_WaitMultiAxis(MOTOR_DONE_Z)) {
            /* 复位步骤，进入覆盖状态 */
            sm->getfoam_step = 0;
            EnterState(sm, WORK_STATE_COVER);
        }
    }
}

/**
  * @brief  覆盖状态 - 回到样品位置，覆盖海绵膜
  * @note   COVER 本质是“带着泡棉再走一遍 PLACE”。
  *         优化：直接复用 PLACE 时保存的下降距离，无需重新测距，节省 500ms 稳定等待 + Modbus 读取时间。
  */
static void State_Cover(SortingStateMachine_t* sm) {

    if (sm->cover_step == 0) {
        /* 移动到样品放置位置 */
        float current_x, current_y;
        Production_Motor_GetPosition(MOTOR_AXIS_X, &current_x);
        Production_Motor_GetPosition(MOTOR_AXIS_Y, &current_y);

        float dx = sm->sample_place_x - current_x;
        float dy = sm->sample_place_y - current_y;
        const float x_eps = 0.5f / PULSES_PER_MM_X;
        const float y_eps = 0.5f / PULSES_PER_MM_Y;
        uint8_t need_x = (fabsf(dx) >= x_eps);
        uint8_t need_y = (fabsf(dy) >= y_eps);

        if (!need_x && !need_y) {
            sm->cover_step = 1;
        } else {
            Motor_Status_t sx = need_x ? Production_Motor_MoveRelative(MOTOR_AXIS_X, dx) : MOTOR_OK;
            Motor_Status_t sy = need_y ? Production_Motor_MoveRelative(MOTOR_AXIS_Y, dy) : MOTOR_OK;

            if (sx == MOTOR_BUSY || sy == MOTOR_BUSY) {
                return;
            }

            if (sx != MOTOR_OK || sy != MOTOR_OK) {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
                return;
            }

            sm->cover_step = 1;
        }
    } else if (sm->cover_step == 1) {
        /* 等待XY轴到位，直接使用PLACE时保存的下降距离，无需重新测距 */
        if (Production_Motor_WaitMultiAxis(MOTOR_DONE_XY)) {
            /* 复用PLACE时保存的下降距离 */
            sm->place_z_descent_mm = sm->sample_place_z_descent_mm;
            sm->cover_step = 3;
        }
    } else if (sm->cover_step == 3) {
        /* 准备Z轴 */
        Motor_Status_t st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->cover_step = 4;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
    } else if (sm->cover_step == 4) {
        /* 等待Z轴准备 */
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            if (Production_Motor_MoveRelative(MOTOR_AXIS_Z, sm->place_z_descent_mm) == MOTOR_OK) {
                sm->cover_step = 5;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->cover_step == 5) {
        /* 等待Z轴到位 */
        if (Production_Motor_WaitMultiAxis(MOTOR_DONE_Z)) {
            /* 关闭真空，释放海绵膜 */
            VacuumOff();
            sm->vacuum_on = 0;
            sm->state_enter_time = osKernelGetTickCount();
            sm->cover_step = 6;
        }
    } else if (sm->cover_step == 6) {
        /* 等待释放稳定 */
        uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
        if (elapsed >= VACUUM_RELEASE_DELAY_MS) {
            Motor_Status_t st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
            if (st == MOTOR_OK || st == MOTOR_BUSY) {
                sm->cover_step = 7;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->cover_step == 7) {
        /* 等待Z轴准备 */
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            if (Production_Motor_MoveZToUpperReferenceFormalCreep() == MOTOR_OK) {
                sm->cover_step = 8;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
    } else if (sm->cover_step == 8) {
        /* 等待Z轴到位 */
        ZReferenceProgress_t z_progress = Production_Motor_AdvanceZReferenceMove();
        uint8_t z_state = (z_progress == Z_REF_PROGRESS_DONE) ? 2U :
                          (z_progress == Z_REF_PROGRESS_FAULT) ? 0U : 1U;
        if (z_state == 0U) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }
        if (z_state == 2U) {
            CompleteCurrentSampleAndHandlePause(sm);
        }
    }
}

/**
  * @brief  进入新状态
  * @note   这里只做统一入口该清的共性字段，不偷偷推进任何具体动作。
  *         这样状态切换仍然保持“显式进入、显式执行”，调试时轨迹更好追。
  */
static void EnterState(SortingStateMachine_t* sm, WorkState_t new_state) {
    sm->work_state = new_state;
    sm->state_enter_time = osKernelGetTickCount();
    sm->track_timeout_ms = 0;
    sm->track_replan_pending = 0;
    sm->track_last_plan_tick_ms = 0;
    if (new_state != WORK_STATE_PLACE) {
        sm->estop_restart_place_pending = 0U;
    }
    if (new_state != WORK_STATE_GETFOAM) {
        sm->estop_restart_getfoam_pending = 0U;
    }
    if (new_state != WORK_STATE_COVER) {
        sm->estop_restart_cover_pending = 0U;
    }
    if (new_state != WORK_STATE_IDLE) {
        sm->xy_ref_idle_armed_tick = 0U;
    }
    if (new_state == WORK_STATE_TRACK) {
        sm->track_step = TRACK_STEP_PLAN_AND_MOVE;
    }
    if (new_state == WORK_STATE_MOVE) {
        sm->move_step = 0;
    }
}

/**
  * @brief  开启真空（继电器吸附）
  * @note   继电器逻辑：PF9低电平=吸附，高电平=关闭。
  */
static void VacuumOn(void) {
    HAL_GPIO_WritePin(VACUUM_RELAY_Port, VACUUM_RELAY_Pin_LOCAL, GPIO_PIN_RESET);
}

/**
  * @brief  关闭真空（继电器释放）
  * @note   安全默认态必须保持高电平关闭。
  */
static void VacuumOff(void) {
    HAL_GPIO_WritePin(VACUUM_RELAY_Port, VACUUM_RELAY_Pin_LOCAL, GPIO_PIN_SET);
}

/**
  * @brief  向侧链发送一次区域补偿命令
  * @note   这里只负责下发 0x76，不改光电触发后的暂停/回零链路。
  */
static void SendZoneCompensationCommand(uint8_t zone_id, uint16_t distance_mm) {
#if ENABLE_RIVAL_LINK
    if (zone_id < 1U || zone_id > ZONE_TOTAL_COUNT || distance_mm == 0U) {
        return;
    }

    (void)RivalProtocol_SendMoveCommand(RIVAL_LINK_UART, zone_id, distance_mm);
#else
    (void)zone_id;
    (void)distance_mm;
#endif
}

/**
  * @brief  手动调整前统一拉回真空安全态
  * @note   调整类命令只用于校准，进入执行前清掉Z轴残留参考/恢复语义，避免旧账串入校准链
  *         它不是完整“复位”，只负责把最容易和手调打架的现场先收干净：
  *         真空关掉、参考搜索停掉、普通 Resume 资格清掉、速度恢复默认。
  */
static void ForceManualAdjustSafeState(SortingStateMachine_t* sm) {
    VacuumOff();
    (void)Production_Motor_CancelXYReferenceSearch(MOTOR_AXIS_X);
    (void)Production_Motor_CancelXYReferenceSearch(MOTOR_AXIS_Y);
    (void)Production_Motor_CancelZReferenceSearch();
    Production_Motor_ClearResume();
    XYRefRestoreDefaultSpeeds();
    if (sm != NULL) {
        sm->vacuum_on = 0;
    }
}

/**
  * @brief  检查状态超时
  * @param  sm: 状态机上下文指针
  * @retval 1=超时, 0=未超时
  */
static uint8_t CheckStateTimeout(SortingStateMachine_t* sm) {
    uint32_t elapsed = osKernelGetTickCount() - sm->state_enter_time;
    uint32_t timeout_ms = 0;

    /* 根据当前工作状态确定超时时间 */
    switch (sm->work_state) {
        case WORK_STATE_IDLE:
            timeout_ms = TIMEOUT_IDLE_MS;
            break;
        case WORK_STATE_TRACK:
            timeout_ms = (sm->track_timeout_ms > 0) ? sm->track_timeout_ms : TIMEOUT_TRACK_MS;
            break;
        case WORK_STATE_PICKUP:
            timeout_ms = TIMEOUT_PICKUP_MS;
            break;
        case WORK_STATE_MOVE:
            timeout_ms = TIMEOUT_MOVE_MS;
            break;
        case WORK_STATE_PLACE:
            timeout_ms = TIMEOUT_PLACE_MS;
            break;
        case WORK_STATE_GETFOAM:
            timeout_ms = TIMEOUT_GETFOAM_MS;
            break;
        case WORK_STATE_COVER:
            timeout_ms = TIMEOUT_COVER_MS;
            break;
        default:
            return 0;
    }

    /* 检查是否超时 */
    if (elapsed >= timeout_ms) {
        if (sm->work_state == WORK_STATE_TRACK) {
            AbortCurrentSample(sm, ERROR_SAMPLE_LOST, 1);
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }

        return 1;
    }

    return 0;
}

/**
  * @brief  请求一次性垂直位置调整
  * @retval 0=已接受, 1=状态不允许/参数无效
  *
  * 协议语义：
  * - 正数 = Z轴向下
  * - 负数 = Z轴向上
  *
  * 当前底层电机语义：
  * - 正数 = Z轴向下
  * - 负数 = Z轴向上
  *
  * 因此此处必须保持协议值原样下传，不能再做额外翻转。
  */
static AckResultCode_t RequestVerticalAdjust(SortingStateMachine_t* sm, float protocol_delta_mm) {
    float current_z;
    float motor_delta_mm;
    float target_z;

    if (sm == NULL) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (IsRivalResumeBusyTransition(sm)) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (sm->sys_state != SYS_STATE_STANDBY && sm->sys_state != SYS_STATE_PAUSE) {
        if (sm->sys_state != SYS_STATE_ERROR && sm->sys_state != SYS_STATE_ESTOP) {
            return ACK_RESULT_INVALID_STATE;
        }
        if (!IsManualAdjustSceneClear(sm)) {
            return ACK_RESULT_WORK_NOT_IDLE;
        }
    }

    if (sm->work_state != WORK_STATE_IDLE) {
        return ACK_RESULT_WORK_NOT_IDLE;
    }

    if (sm->vertical_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (sm->axis_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (!Production_Motor_IsReached(MOTOR_AXIS_Z)) {
        return ACK_RESULT_AXIS_NOT_READY;
    }

    if (fabsf(protocol_delta_mm) < 0.01f) {
        return ACK_RESULT_INVALID_PARAM;
    }

    /* 协议语义与当前底层电机语义一致，直接透传 */
    motor_delta_mm = protocol_delta_mm;

    Production_Motor_GetPosition(MOTOR_AXIS_Z, &current_z);
    target_z = current_z + motor_delta_mm;

    if (target_z < MIN_POSITION_Z_MM || target_z > MAX_POSITION_Z_MM) {
        return ACK_RESULT_OUT_OF_RANGE;
    }

    ForceManualAdjustSafeState(sm);
    sm->vertical_adjust_pending = 1;
    sm->vertical_adjust_step = 0;
    sm->vertical_adjust_motor_delta_mm = motor_delta_mm;
    sm->vertical_adjust_start_tick = osKernelGetTickCount();

    return ACK_RESULT_ACCEPTED;
}

/**
  * @brief  请求一次性X/Y单轴位置调整
  * @retval 0=已接受, 1=状态不允许/参数无效
  */
static AckResultCode_t RequestAxisAdjust(SortingStateMachine_t* sm, MotorAxis_t axis, float delta_mm) {
    float current_position;
    float target_position;
    float min_position;
    float max_position;

    if (sm == NULL) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (IsRivalResumeBusyTransition(sm)) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (axis != MOTOR_AXIS_X && axis != MOTOR_AXIS_Y) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (sm->sys_state != SYS_STATE_STANDBY && sm->sys_state != SYS_STATE_PAUSE) {
        if (sm->sys_state != SYS_STATE_ERROR && sm->sys_state != SYS_STATE_ESTOP) {
            return ACK_RESULT_INVALID_STATE;
        }
        if (!IsManualAdjustSceneClear(sm)) {
            return ACK_RESULT_WORK_NOT_IDLE;
        }
    }

    if (sm->work_state != WORK_STATE_IDLE) {
        return ACK_RESULT_WORK_NOT_IDLE;
    }

    if (sm->vertical_adjust_pending || sm->axis_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (!Production_Motor_IsReached(axis)) {
        return ACK_RESULT_AXIS_NOT_READY;
    }

    if (fabsf(delta_mm) < 0.01f) {
        return ACK_RESULT_INVALID_PARAM;
    }

    Production_Motor_GetPosition(axis, &current_position);
    target_position = current_position + delta_mm;

    if (axis == MOTOR_AXIS_X) {
        min_position = MIN_POSITION_X_MM;
        max_position = MAX_POSITION_X_MM;
    } else {
        min_position = MIN_POSITION_Y_MM;
        max_position = MAX_POSITION_Y_MM;
    }

    if (target_position < min_position || target_position > max_position) {
        return ACK_RESULT_OUT_OF_RANGE;
    }

    ForceManualAdjustSafeState(sm);
    XYRefRestoreDefaultSpeeds();
    sm->axis_adjust_pending = 1;
    sm->axis_adjust_step = 0;
    sm->axis_adjust_axis = (uint8_t)axis;
    sm->axis_adjust_delta_mm = delta_mm;
    sm->axis_adjust_start_tick = osKernelGetTickCount();

    return ACK_RESULT_ACCEPTED;
}

/**
  * @brief  请求一次性区域升降手动校准
  * @retval ACK结果码
  */
static AckResultCode_t RequestZoneLiftAdjust(SortingStateMachine_t* sm,
                                             uint8_t zone_id,
                                             uint8_t direction,
                                             float distance_mm) {
    HAL_StatusTypeDef status;

    if (sm == NULL) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (IsRivalResumeBusyTransition(sm)) {
        return ACK_RESULT_BUSY_TRANSITION;
    }

    if (sm->sys_state != SYS_STATE_STANDBY && sm->sys_state != SYS_STATE_PAUSE) {
        if (sm->sys_state != SYS_STATE_ERROR && sm->sys_state != SYS_STATE_ESTOP) {
            return ACK_RESULT_INVALID_STATE;
        }
        if (!IsManualAdjustSceneClear(sm)) {
            return ACK_RESULT_WORK_NOT_IDLE;
        }
    }

    if (sm->work_state != WORK_STATE_IDLE) {
        return ACK_RESULT_WORK_NOT_IDLE;
    }

    if (sm->vertical_adjust_pending || sm->axis_adjust_pending) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    if (zone_id < 1U || zone_id > ZONE_TOTAL_COUNT) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (direction != ZONE_LIFT_DIR_UP && direction != ZONE_LIFT_DIR_DOWN) {
        return ACK_RESULT_INVALID_PARAM;
    }

    if (!(distance_mm >= 1.0f) || distance_mm > 65535.0f) {
        return ACK_RESULT_INVALID_PARAM;
    }

#if !ENABLE_RIVAL_LINK
    /*
     * 本地 Shell 模式下，UART4 不再承担中层 <-> 下层协议链路，
     * 因此区域升降调整命令必须在中层本地直接拒绝，不能假装“已受理并转发”。
     */
    return ACK_RESULT_INVALID_STATE;
#else
    status = RivalProtocol_SendManualZoneAdjust(
        RIVAL_LINK_UART,
        zone_id,
        (direction == ZONE_LIFT_DIR_UP) ? RIVAL_MANUAL_ZONE_DIR_UP : RIVAL_MANUAL_ZONE_DIR_DOWN,
        distance_mm
    );

    if (status != HAL_OK) {
        return ACK_RESULT_ADJUST_BUSY;
    }

    ForceManualAdjustSafeState(sm);
    return ACK_RESULT_ACCEPTED;
#endif
}

/**
  * @brief  非阻塞处理一次性垂直位置调整
  * @note   这条链有两个合法收尾口：
  *         - 正常相对位移完成后直接结束（step0-2）
  *         - 途中命中下参考后，先把下参考真值收进账本，再强制回上参考安全收口（step3-5）
  *         也就是说“手调 Z”最终追求的不只是到用户请求位移，还要保证现场别停在危险低位。
  */
static void ProcessVerticalAdjust(SortingStateMachine_t* sm) {
    Motor_Status_t st;
    uint32_t elapsed_ticks;
    uint8_t z_state;

    if (sm == NULL || !sm->vertical_adjust_pending) {
        return;
    }

    elapsed_ticks = osKernelGetTickCount() - sm->vertical_adjust_start_tick;
    if (elapsed_ticks >= (MANUAL_VERTICAL_ADJUST_TIMEOUT_MS)) {
        (void)Production_Motor_CancelZReferenceSearch();
        Production_Motor_ClearResumeAxis(MOTOR_AXIS_Z);
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return;
    }

    if (sm->vertical_adjust_step == 0) {
        st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->vertical_adjust_step = 1;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return;
    }

    if (sm->vertical_adjust_step == 1) {
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            st = Production_Motor_MoveRelative(MOTOR_AXIS_Z, sm->vertical_adjust_motor_delta_mm);
            if (st == MOTOR_OK) {
                sm->vertical_adjust_step = 2;
            } else if (st != MOTOR_BUSY) {
                Production_Motor_FinishVertical(MOTOR_AXIS_Z);
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
        return;
    }

    if (sm->vertical_adjust_step == 2) {
        if (Production_Motor_IsReached(MOTOR_AXIS_Z)) {
            sm->vertical_adjust_pending = 0;
            sm->vertical_adjust_step = 0;
            sm->vertical_adjust_motor_delta_mm = 0.0f;
            sm->vertical_adjust_start_tick = 0U;
        }
        return;
    }

    if (sm->vertical_adjust_step == 3) {
        st = Production_Motor_PrepareVertical(MOTOR_AXIS_Z);
        if (st == MOTOR_OK || st == MOTOR_BUSY) {
            sm->vertical_adjust_step = 4;
        } else {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return;
    }

    if (sm->vertical_adjust_step == 4) {
        if (Production_Motor_IsVerticalReady(MOTOR_AXIS_Z)) {
            if (Production_Motor_MoveZToUpperReference() == MOTOR_OK) {
                sm->vertical_adjust_step = 5;
            } else {
                EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            }
        }
        return;
    }

    if (sm->vertical_adjust_step == 5) {
        {
            ZReferenceProgress_t z_progress = Production_Motor_AdvanceZReferenceMove();
            z_state = (z_progress == Z_REF_PROGRESS_DONE) ? 2U :
                      (z_progress == Z_REF_PROGRESS_FAULT) ? 0U : 1U;
        }
        if (z_state == 0U) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
            return;
        }
        if (z_state == 2U) {
            sm->vertical_adjust_pending = 0;
            sm->vertical_adjust_step = 0;
            sm->vertical_adjust_motor_delta_mm = 0.0f;
            sm->vertical_adjust_start_tick = 0U;
        }
    }
}

/**
  * @brief  非阻塞处理一次性X/Y单轴位置调整
  */
static void ProcessAxisAdjust(SortingStateMachine_t* sm) {
    MotorAxis_t axis;
    uint32_t elapsed_ticks;
    Motor_Status_t st;

    if (sm == NULL || !sm->axis_adjust_pending) {
        return;
    }

    elapsed_ticks = osKernelGetTickCount() - sm->axis_adjust_start_tick;
    if (elapsed_ticks >= (MANUAL_AXIS_ADJUST_TIMEOUT_MS)) {
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return;
    }

    axis = (MotorAxis_t)sm->axis_adjust_axis;
    if (axis != MOTOR_AXIS_X && axis != MOTOR_AXIS_Y) {
        EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        return;
    }

    if (sm->axis_adjust_step == 0) {
        XYRefRestoreDefaultSpeeds();
        st = Production_Motor_MoveRelative(axis, sm->axis_adjust_delta_mm);
        if (st == MOTOR_OK) {
            sm->axis_adjust_step = 1;
        } else if (st != MOTOR_BUSY) {
            EnterLatchedFault(sm, ERROR_POSITION_INVALID);
        }
        return;
    }

    if (sm->axis_adjust_step == 1) {
        if (Production_Motor_IsReached(axis)) {
            sm->axis_adjust_pending = 0;
            sm->axis_adjust_step = 0;
            sm->axis_adjust_axis = MOTOR_AXIS_X;
            sm->axis_adjust_delta_mm = 0.0f;
            sm->axis_adjust_start_tick = 0U;
        }
    }
}
