/**
  ******************************************************************************
  * @file           : sorting_state_machine.h
  * @brief          : 分拣状态机模块头文件
  ******************************************************************************
  * @attention
  *
  * 本模块实现分拣系统的核心状态机：
  *
  * 工作状态（分拣流程）：
  * IDLE → TRACK → PICKUP → MOVE → PLACE → GETFOAM → COVER → IDLE
  *
  * 系统状态（全局控制）：
  * STANDBY / RUNNING / PAUSE / HOMING / ERROR / ESTOP
  *
  ******************************************************************************
  */

#ifndef __SORTING_STATE_MACHINE_H__
#define __SORTING_STATE_MACHINE_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "production_types.h"
#include "sample_queue.h"
#include "dynamic_zone_planner.h"  /* 动态区域规划（替代固定区域） */
#include "intercept_calculator.h"
#include "position_storage.h"
#include "production_motor.h"
#include "production_uart.h"

/* Exported constants --------------------------------------------------------*/

/** @brief XY参考输入去抖确认时间 (ms)；事件命中和起始短路认零都复用此值 */
#define XY_REF_DEBOUNCE_MS             5U

/** @brief Z参考输入去抖确认时间 (ms) */
#define Z_REF_DEBOUNCE_MS              5U

/**
  * @brief  测距回零相关参数
  * @note   用于优化回零速度：先快速移动到接近上参考点，再慢速爬行到光电传感器
  */
#define HOMING_DISTANCE_MARGIN_MM      10.0f   /**< 快速移动时距离上参考点的余量 (mm) */
#define HOMING_FAST_MOVE_RPM           350U    /**< 快速移动使用的速度 (RPM) */
#define HOMING_SENSOR_READ_TIMEOUT_MS  500U    /**< 传感器读取超时时间 (ms) */

/**
  * @brief  XY 角落回零参数
  * @note   传感器触发后把当前位置设为 (0,0)，然后移动固定偏移到中心
  *         偏移值 = 传感器到中心的距离，根据机械尺寸填写
  */
#define CORNER_HOME_OFFSET_X_MM       (675.0f)   /**< 传感器触发后 X 轴移动到中心的距离 (mm) */
#define CORNER_HOME_OFFSET_Y_MM       (765.0f)   /**< 传感器触发后 Y 轴移动到中心的距离 (mm) */
#define CORNER_HOME_SPEED_RPM         (80U)     /**< 角落回零运动速度 (RPM) */
#define CORNER_HOME_TIMEOUT_MS        (30000U)   /**< 角落回零超时 (ms) */

/* Exported types ------------------------------------------------------------*/

/* XY 参考校准的触发来源。
 * 同一套轴级搜索逻辑会复用于两种业务语义：
 * - FORMAL_HOME: 正式回零，属于启动/复位/暂停收尾主链
 * - AUTO_MAINT: 自动维护，只能在运行中空闲窗口偷偷补一轮 */
typedef enum {
    XY_REF_MODE_NONE = 0,         /**< 当前没有XY参考校准链在运行 */
    XY_REF_MODE_AUTO_MAINT,       /**< 运行中空闲窗口触发的自动维护校准 */
    XY_REF_MODE_FORMAL_HOME,      /**< 正式回零链中的XY参考校准 */
    XY_REF_MODE_CORNER_HOME       /**< 角落回零模式：向角落运动直到传感器触发 */
} XYRefMode_t;

/* 单轴 XY 参考搜索阶段。
 * 状态机靠它判断某一轴当前是在：
 * - 按软件坐标回0
 * - 从软件0点反向做单段低速搜索
 * - 已成功完成
 * - 被业务中止
 * - 已明确失败 */
typedef enum {
    XY_REF_AXIS_IDLE = 0,         /**< 当前轴尚未开始本轮参考搜索 */
    XY_REF_AXIS_SOFT_HOME,        /**< 先按软件坐标回到0，作为本地校准前置动作 */
    XY_REF_AXIS_MOVE_TO_WINDOW,   /**< 历史保留状态，当前正式XY参考链不再使用 */
    XY_REF_AXIS_SLOW_SEARCH,      /**< 已从软件0点出发，进入反向单段低速搜索 */
    XY_REF_AXIS_EXTEND_SEARCH,    /**< 历史保留状态，当前正式XY参考链不再使用 */
    XY_REF_AXIS_DONE,             /**< 当前轴已成功命中并完成重锚定 */
    XY_REF_AXIS_ABORTED,          /**< 当前轴被样品/急停等外部事件中止 */
    XY_REF_AXIS_FAULT             /**< 当前轴参考搜索失败 */
} XYRefAxisState_t;

/* XY 参考诊断原因。
 * 这些值不是用户态错误码，而是给调试/联调用的细分诊断。
 * 现场出现 ERROR_POSITION_INVALID 时，通常要结合这组值看是窗口启动失败、
 * 去抖被打回、双轴同时高电平，还是搜索链中途丢了 active。 */
typedef enum {
    XY_REF_DIAG_NONE = 0,                     /**< 当前没有记录XY参考诊断 */
    XY_REF_DIAG_WINDOW_MOVE_START_FAILED,    /**< 去窗口前沿的第一段运动启动失败 */
    XY_REF_DIAG_SEARCH_MOVE_START_FAILED,    /**< 进入低速搜索/补找的第二段运动启动失败 */
    XY_REF_DIAG_WINDOW_MISS,                 /**< 低速穿越预期零点窗口后仍未命中 */
    XY_REF_DIAG_EXTEND_MISS,                 /**< 有限补找走完仍未命中 */
    XY_REF_DIAG_UNEXPECTED_TRIGGER,          /**< 当前上下文不该触发参考事件，却收到了高电平 */
    XY_REF_DIAG_BOTH_ACTIVE,                 /**< X/Y 参考同时有效且当前上下文不合法 */
    XY_REF_DIAG_DEBOUNCE_REJECTED,           /**< 去抖后二次确认失败 */
    XY_REF_DIAG_COMMIT_FAILED,               /**< 安全任务尝试提交参考命中失败 */
    XY_REF_DIAG_ACTIVE_STATE_LOST,           /**< 搜索尚未结束，但轴级 active 状态提前丢失 */
    XY_REF_DIAG_RESET_CONFIRM_NOT_READY,     /**< 二次及以后RESET确认时，X/Y参考点未到位 */
    XY_REF_DIAG_SEARCH_MISS                  /**< 从软件0点反向固定窗口慢搜走完仍未命中 */
} XYRefDiagReason_t;

/* 暂停上下文来源。
 * 当前只细分“满框后允许跳过 GETFOAM/COVER”的特殊暂停语义，
 * 后续若再扩展其他暂停来源，统一在这里挂原因码。 */
typedef enum {
    PAUSE_CONTEXT_NONE = 0,                 /**< 当前没有挂起的特殊暂停上下文 */
    PAUSE_CONTEXT_ZONE_FULL_SKIP_FOAM       /**< 当前样品区满框，当前样品完成后允许跳过珍珠棉流程 */
} PauseContextReason_t;

/**
  * @brief  分拣状态机上下文结构
  */
typedef struct {
    /* 系统状态 */
    SystemState_t sys_state;          /**< 当前系统状态 */
    WorkState_t work_state;           /**< 当前工作状态 */
    uint8_t homed;                    /**< 1=已完成正式回零，坐标参考可信 */

    /* 样品队列 */
    SampleQueue_t sample_queue;       /**< 样品队列 */

    /* 当前处理的样品 */
    SampleData_t current_sample;      /**< 当前正在处理的样品 */
    uint8_t has_current_sample;       /**< 是否有当前样品 */
    uint32_t current_sample_timestamp; /**< 当前样品的时间戳（用于队列查找） */
    uint16_t current_sample_sequence;  /**< 当前样品的序列号（用于队列查找） */

    /* 拦截计划 */
    InterceptPlan_t intercept_plan;   /**< 当前拦截计划 */

    /* 目标位置 */
    float target_zone_x;              /**< 目标区域X坐标 */
    float target_zone_y;              /**< 目标区域Y坐标 */
    uint8_t target_zone_id;           /**< 目标区域ID */

    /* 海绵膜相关 */
    float foam_zone_x;                /**< 海绵膜区域X坐标 */
    float foam_zone_y;                /**< 海绵膜区域Y坐标 */
    float sample_place_x;             /**< 样品放置位置X（用于覆盖海绵膜） */
    float sample_place_y;             /**< 样品放置位置Y（用于覆盖海绵膜） */

    /* 状态机内部标志
     * 这几组字段最容易看懵：
     * 1. pause_*      = “当前样品正常收尾后要不要停，以及为什么停”
     * 2. estop_*      = “ESTOP 打断后，恢复时要不要补额外收口动作”
     * 3. reset_*      = “当前是否正处于 RESET 恢复链，以及后续 RESET 是否被收紧”
     * 4. track_*      = “TRACK 当前那次拦截计划是否还有效，是否需要重算”
     */
    uint8_t z_prepared;               /**< Z轴是否已准备好 */
    uint8_t vacuum_on;                /**< 真空是否开启 */
    uint8_t pause_pending;            /**< 1=当前样品正常完成后要切 Pause/Homing；不是“立刻停” */
    uint8_t pause_context_reason;     /**< PauseContextReason_t，说明这次 pause_pending 为啥挂起 */
    uint8_t pause_context_zone_id;    /**< 满框暂停时关联的样品区；普通 Pause 时为 0 */
    uint8_t estop_deferred_pause_pending; /**< ESTOP 前已经挂起的“做完当前样品再暂停”意图 */
    uint8_t reset_pending;            /**< 1=当前这轮流程是 RESET 触发的正式恢复链 */
    uint8_t reset_retry_requires_manual_confirm; /**< 首次 RESET 失败后置 1；后续 RESET 只允许做参考点确认 */
    uint32_t pause_context_sample_timestamp; /**< pause_context 绑定的那颗样品时间戳，防止脏语义串到下一颗 */
    uint16_t pause_context_sample_sequence;  /**< pause_context 绑定的那颗样品序列号 */
    uint32_t state_enter_time;        /**< 进入当前状态的时间 */
    uint32_t track_timeout_ms;        /**< 当前样品TRACK动态超时（0=使用默认值） */
    float pending_conveyor_speed_mm_s; /**< 待应用的传送带速度(mm/s) */
    uint8_t conveyor_speed_update_pending; /**< 是否有待应用的传送带速度更新 */
    uint8_t track_replan_pending;     /**< 1=当前 TRACK 那次旧拦截计划已过期，下一拍要重算 */
    uint32_t track_last_plan_tick_ms; /**< 上次生成/更新拦截计划的 tick，用于限频与防抖 */

    /* 各状态的步骤计数器（替代static变量） */
    uint8_t homing_step;              /**< 回零状态步骤 */
    uint8_t homing_sensor_read_step;  /**< 测距回零：传感器读取步骤 (0=未开始, 1=读取中, 2=完成) */
    float homing_calculated_distance; /**< 测距回零：计算出的到上参考点的距离 (mm) */
    uint32_t homing_sensor_start_tick; /**< 测距回零：传感器读取开始时间戳 */
    uint8_t track_step;               /**< 追踪状态内部步骤 */
    uint8_t pickup_step;              /**< 吸附状态步骤 */
    uint8_t place_step;               /**< 放置状态步骤 */
    float place_z_descent_mm;         /**< 本次放置根据Modbus测距计算出的Z轴下降距离(mm) */
    uint32_t place_modbus_start_tick; /**< 放置状态开始读取Modbus传感器的时间戳 */
    uint8_t getfoam_step;             /**< 取膜状态步骤 */
    float getfoam_z_descent_mm;       /**< 取膜根据Modbus测距计算出的Z轴下降距离(mm) */
    uint32_t getfoam_modbus_start_tick; /**< 取膜状态开始读取Modbus传感器的时间戳 */
    uint8_t cover_step;               /**< 覆盖状态步骤 */
    float sample_place_z_descent_mm;  /**< PLACE时计算的Z轴下降距离(mm)，供COVER复用，避免重复测距 */
    uint8_t move_step;                /**< 移动状态步骤 */
    uint32_t move_settle_tick;        /**< XY到位后稳定等待起始tick；用于Modbus传感器读取前确保电机停稳 */
    uint8_t sensor_triggered_motor_id; /**< 满框/侧链事件关联的 motor_id；用于 HOMING 收尾时决定是否补发 0x78 */
    uint32_t homing_complete_delay_start_tick; /**< HOMING 已完成但 0x78 还在延后窗口内时的起始 tick */
    uint8_t rival_resume_gate_pending; /**< 1=下层已确认本批含样品区延迟回零，后续 START 需进入升降等待链 */
    uint8_t rival_resume_ready_received; /**< 1=已收到下层 READY_TO_RUN，上层 START 后可立即切 RUNNING */
    uint8_t rival_resume_start_accepted; /**< 1=本轮 gate 下的 START 已受理并已通知下层开始回零 */
    uint8_t rival_resume_gate_motor_id; /**< 当前这轮延迟回零 gate 绑定的代表 motor_id */
    uint8_t rival_resume_expected_motor_id; /**< 当前这轮刚发出 0x78 后，期待收到延迟回零通知的代表 motor_id */
    uint32_t rival_resume_wait_start_tick; /**< 本轮 START 进入升降等待链的起始 tick；超时则转联动恢复故障 */
    uint8_t vertical_adjust_pending;  /**< 垂直位置调整待执行标志 */
    uint8_t vertical_adjust_step;     /**< 垂直位置调整执行步骤 */
    float vertical_adjust_motor_delta_mm; /**< 垂直位置调整位移（电机语义） */
    uint32_t vertical_adjust_start_tick; /**< 垂直位置调整起始时间戳 */
    uint8_t axis_adjust_pending;      /**< X/Y单轴位置调整待执行标志 */
    uint8_t axis_adjust_step;         /**< X/Y单轴位置调整执行步骤 */
    uint8_t axis_adjust_axis;         /**< X/Y单轴位置调整目标轴 */
    float axis_adjust_delta_mm;       /**< X/Y单轴位置调整位移 */
    uint32_t axis_adjust_start_tick;  /**< X/Y单轴位置调整起始时间戳 */
    /* XY参考闭环/自动维护上下文 */
    uint8_t xy_ref_active;            /**< XY参考校准总开关：1=当前正跑X/Y参考链 */
    uint8_t xy_ref_mode;              /**< XYRefMode_t，区分正式回零还是自动维护 */
    uint8_t xy_ref_x_state;           /**< XYRefAxisState_t，X轴当前参考阶段 */
    uint8_t xy_ref_y_state;           /**< XYRefAxisState_t，Y轴当前参考阶段 */
    uint8_t xy_ref_x_need_recalib;    /**< X轴是否被标记为“后续空闲时必须补校” */
    uint8_t xy_ref_y_need_recalib;    /**< Y轴是否被标记为“后续空闲时必须补校” */
    uint8_t xy_ref_x_refine_from_positive; /**< X轴本地找补是否从X+侧窗口起步 */
    uint8_t xy_ref_y_refine_from_positive; /**< Y轴本地找补是否从Y+侧窗口起步 */
    uint32_t xy_ref_x_soft_home_settle_start_tick; /**< X轴软件回零到位后的静稳确认起始tick；0=尚未进入窗口 */
    uint32_t xy_ref_y_soft_home_settle_start_tick; /**< Y轴软件回零到位后的静稳确认起始tick；0=尚未进入窗口 */
    uint32_t xy_ref_last_success_tick; /**< 上次XY参考成功时间，用于最长间隔判断 */
    uint32_t xy_ref_processed_count_since_last_success; /**< 上次XY参考成功后累计处理样品数 */
    uint32_t xy_ref_idle_armed_tick;  /**< 自动维护校准空闲计时起点；为0表示当前未armed */
    uint8_t xy_ref_pending_abort_reason; /**< XY校准待处理中止原因，见 XY_REF_ABORT_REASON_* */
    uint8_t xy_ref_last_diag_reason;  /**< 最近一轮XY参考诊断原因，见XYRefDiagReason_t */
    uint8_t xy_ref_last_diag_axis;    /**< 最近一轮XY参考诊断轴，MOTOR_AXIS_MAX表示无单轴归属 */
    uint32_t xy_ref_last_diag_tick;   /**< 最近一轮XY参考诊断时间戳 */

    /* 正式回零/安全抬升/Z参考故障上下文
     * 这几位别混：
     * - formal_homing_restart_required = 正式回零被打断，只能整轮重来
     * - reset_safe_raise_*             = RESET 前先把 Z 抬到安全上方
     * - estop_resume_safe_raise_*      = ESTOP 恢复运行前先把 Z 收回上参考
     * - estop_restart_place_pending    = 这次 safe raise 完成后，要不要把 PLACE 从头重启
     * - estop_restart_getfoam_pending  = 这次 safe raise 完成后，要不要把 GETFOAM 下压从 step1 重启
     * - estop_restart_cover_pending    = 这次 safe raise 完成后，要不要把 COVER 下压从 step1 重启
     */
    uint8_t formal_homing_restart_required; /**< 1=正式 HOMING 被 ESTOP 打断；START 后必须完整重走 HOMING */
    uint8_t reset_safe_raise_pending; /**< 1=RESET 这轮恢复链在正式回零前要先做安全抬升 */
    uint8_t reset_safe_raise_step;    /**< RESET 安全抬升的小状态机步骤号 */
    uint8_t estop_resume_safe_raise_pending; /**< 1=ESTOP 恢复运行前要先把 Z 收回上参考/安全位 */
    uint8_t estop_resume_safe_raise_step;    /**< ESTOP 恢复安全抬升的小状态机步骤号 */
    uint8_t estop_restart_place_pending; /**< 1=PLACE 下压半路被 ESTOP 打断；safe raise 后把本次 PLACE 从 step0 重启 */
    uint8_t estop_restart_getfoam_pending; /**< 1=GETFOAM 下压半路被 ESTOP 打断；safe raise 后把本次 GETFOAM 从 step1 重启 */
    uint8_t estop_restart_cover_pending; /**< 1=COVER 下压半路被 ESTOP 打断；safe raise 后把本次 COVER 从 step1 重启 */
    uint8_t z_ref_last_fault_reason; /**< 最近一次Z参考故障细分原因 */
    uint32_t z_ref_last_fault_tick;  /**< 最近一次Z参考故障时间戳 */
    uint8_t fault_detail_domain;     /**< 最近一次锁定故障上报时冻结的细分来源域 */
    uint8_t fault_detail_code;       /**< 最近一次锁定故障上报时冻结的细分原因码 */
    uint8_t fault_detail_axis;       /**< 最近一次锁定故障上报时冻结的细分轴 */

    /* 错误信息 */
    ErrorCode_t last_error;           /**< 最后一个错误码 */

    /* 串口句柄 */
    UART_HandleTypeDef* huart;        /**< 通信串口句柄 */

} SortingStateMachine_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief  初始化分拣状态机
  * @param  sm: 状态机上下文指针
  * @param  huart: 通信串口句柄
  * @retval 无
  */
void SortingStateMachine_Init(SortingStateMachine_t* sm, UART_HandleTypeDef* huart);

/**
  * @brief  状态机主循环（在FreeRTOS任务中调用）
  * @param  sm: 状态机上下文指针
  * @retval 无
  * @note   应在主循环中周期性调用
  * @note   执行顺序固定为：
  *         1. 应用传送带速度更新并推进样品实时位置
  *         2. 按 sys_state 处理 ESTOP/ERROR/PAUSE/HOMING/STANDBY/RUNNING
  *         3. RUNNING 下再分发到 IDLE/TRACK/PICKUP/MOVE/PLACE/GETFOAM/COVER
  */
void SortingStateMachine_Run(SortingStateMachine_t* sm);

/**
  * @brief  处理接收到的命令
  * @param  sm: 状态机上下文指针
  * @param  frame: 接收到的帧
  * @retval 无
  */
void SortingStateMachine_ProcessCommand(SortingStateMachine_t* sm, const UartFrame_t* frame);
void SortingStateMachine_HandleRivalDeferredState(SortingStateMachine_t* sm,
                                                  uint8_t phase,
                                                  uint8_t motor_id);

/**
  * @brief  添加样品到队列
  * @param  sm: 状态机上下文指针
  * @param  zone_id: 目标区域ID
  * @param  camera_x: 摄像头位置X坐标 (float)
  * @retval 0=成功, 1=队列已满, 2=无效区域
  */
uint8_t SortingStateMachine_AddSample(SortingStateMachine_t* sm, 
                                      uint8_t zone_id, 
                                      float camera_x,
                                      float length_x,
                                      float width_y);

/**
  * @brief  开始工作
  * @param  sm: 状态机上下文指针
  * @retval 0=成功, 1=状态不允许
  */
uint8_t SortingStateMachine_Start(SortingStateMachine_t* sm);

/**
  * @brief  暂停工作
  * @param  sm: 状态机上下文指针
  * @retval 0=成功, 1=状态不允许
  */
uint8_t SortingStateMachine_Pause(SortingStateMachine_t* sm);

/**
  * @brief  恢复工作
  * @param  sm: 状态机上下文指针
  * @retval 0=成功, 1=状态不允许
  */
uint8_t SortingStateMachine_Resume(SortingStateMachine_t* sm);

/**
  * @brief  急停
  * @param  sm: 状态机上下文指针
  * @retval 无
  */
void SortingStateMachine_EmergencyStop(SortingStateMachine_t* sm);

/**
  * @brief  复位
  * @param  sm: 状态机上下文指针
  * @retval 0=成功, 1=状态不允许
  */
uint8_t SortingStateMachine_Reset(SortingStateMachine_t* sm);

/**
  * @brief  开始回零
  * @param  sm: 状态机上下文指针
  * @retval 0=成功, 1=状态不允许
  */
uint8_t SortingStateMachine_StartHoming(SortingStateMachine_t* sm);

/**
  * @brief  直接进入锁定型故障
  * @param  sm: 状态机上下文指针
  * @param  error: 故障码
  */
void SortingStateMachine_ForceFault(SortingStateMachine_t* sm, ErrorCode_t error);

/**
  * @brief  清空当前/最近一轮XY参考诊断信息
  * @param  sm: 状态机上下文指针
  */
void SortingStateMachine_ClearXYReferenceDiag(SortingStateMachine_t* sm);

/**
  * @brief  挂起“当前样品区满框，完成当前样品后跳过珍珠棉流程”的暂停上下文
  * @param  sm: 状态机上下文指针
  * @param  zone_id: 触发满框的样品区ID
  * @retval 无
  */
void SortingStateMachine_ArmZoneFullPauseContext(SortingStateMachine_t* sm, uint8_t zone_id);

/**
  * @brief  记录一条XY参考诊断信息
  * @param  sm: 状态机上下文指针
  * @param  axis: 触发诊断的轴，允许传MOTOR_AXIS_MAX表示无单轴归属
  * @param  reason: 诊断原因
  */
void SortingStateMachine_RecordXYReferenceDiag(SortingStateMachine_t* sm,
                                               MotorAxis_t axis,
                                               XYRefDiagReason_t reason);

/**
  * @brief  判断某轴当前XY参考高电平是否处于合法上下文
  * @param  sm: 状态机上下文指针
  * @param  axis: 仅接受MOTOR_AXIS_X / MOTOR_AXIS_Y
  * @retval 1=合法, 0=非法
  * @note   用于处理X/Y同时高电平时的组合判定，避免把正常并行到位误判为故障
  */
uint8_t SortingStateMachine_IsXYReferenceLevelLegal(const SortingStateMachine_t* sm,
                                                    MotorAxis_t axis);

/**
  * @brief  处理垂直手动调整过程中的参考点命中
  * @param  sm: 状态机上下文指针
  * @param  gpio_pin: 触发引脚
  */
void SortingStateMachine_HandleVerticalAdjustReferenceHit(SortingStateMachine_t* sm, uint16_t gpio_pin);

/**
  * @brief  获取当前系统状态
  * @param  sm: 状态机上下文指针
  * @retval 系统状态
  */
SystemState_t SortingStateMachine_GetSystemState(const SortingStateMachine_t* sm);

/**
  * @brief  获取当前工作状态
  * @param  sm: 状态机上下文指针
  * @retval 工作状态
  */
WorkState_t SortingStateMachine_GetWorkState(const SortingStateMachine_t* sm);

/**
  * @brief  获取队列中样品数量
  * @param  sm: 状态机上下文指针
  * @retval 样品数量
  */
uint8_t SortingStateMachine_GetQueueCount(const SortingStateMachine_t* sm);

/**
  * @brief  获取最后一个错误码
  * @param  sm: 状态机上下文指针
  * @retval 错误码
  */
ErrorCode_t SortingStateMachine_GetLastError(const SortingStateMachine_t* sm);

/**
  * @brief  设置传送带速度
  * @param  sm: 状态机上下文指针
  * @param  speed: 速度 (mm/s)
  * @retval 无
  */
void SortingStateMachine_SetConveyorSpeed(SortingStateMachine_t* sm, float speed);

/**
  * @brief  设置摄像头偏移量
  * @param  sm: 状态机上下文指针
  * @param  offset_mm: 偏移量 (mm)
  * @retval 无
  */
void SortingStateMachine_SetCameraOffset(SortingStateMachine_t* sm, float offset_mm);

/**
  * @brief  设置Z轴下降时间
  * @param  sm: 状态机上下文指针
  * @param  time_ms: Z轴从启动下降到到达吸附高度的时间 (ms)
  * @retval 无
  */
void SortingStateMachine_SetZDescentTime(SortingStateMachine_t* sm, uint16_t time_ms);

/**
  * @brief  获取Z轴下降时间
  * @param  sm: 状态机上下文指针
  * @retval Z轴从启动下降到到达吸附高度的时间 (ms)
  */
uint16_t SortingStateMachine_GetZDescentTime(const SortingStateMachine_t* sm);

/* ============================================================================
 * 全局变量声明(供外部模块使用)
 * ============================================================================ */

/**
  * @brief  全局分拣状态机实例(在main.c中定义)
  */
extern SortingStateMachine_t g_state_machine;

#ifdef __cplusplus
}
#endif

#endif /* __SORTING_STATE_MACHINE_H__ */
