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
 * IDLE → [区域首次PREMEASURE] → TRACK → PICKUP → MOVE → PLACE → GETFOAM → COVER → IDLE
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
#include "zone_manager.h"  /* 固定区域表（一个ID一个区域，替代动态规划） */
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
  * @brief  COVER 蛙跳：Z 提前下降时的贴料堆顶包络余量 (mm)
  * @note   仅 COVER 覆盖阶段启用，其他状态维持原安全联锁。
  *         语义：吸盘带着珍珠棉在 XY 移动中提前下降，棉底面最终停在
  *         "路径约束料堆顶上方 COVER_LEAPFROG_CLEARANCE_MM" 处，
  *         保证低空平移不刮到路径上经过的任何区域料堆。
  *         Z提前量 = 约束下降距离 − 本臂放置偏移 − 包络余量 − 棉厚。
  */
#define COVER_LEAPFROG_CLEARANCE_MM  30.0f   /**< 贴料堆顶包络余量 */
#define COVER_FOAM_THICKNESS_MM      10.0f   /**< 珍珠棉厚度：吸盘比棉底面高此值 */

/**
  * @brief  测距回零相关参数
  * @note   用于优化回零速度：先快速移动到接近上参考点，再慢速爬行到光电传感器
  */
#define HOMING_DISTANCE_MARGIN_MM      10.0f   /**< 快速移动时距离上参考点的余量 (mm) */
#define HOMING_FAST_MOVE_RPM           175U    /**< 快速移动使用的速度 (RPM)，半速档：350→175 */
#define HOMING_SENSOR_READ_TIMEOUT_MS  500U    /**< 传感器读取超时时间 (ms) */

/**
  * @brief  XY 角落回零参数
  * @note   传感器触发后把当前位置设为 (0,0)，再沿 X 朝机台中心回收一段距离
  *         作为该臂的停靠点；两臂各回各的零点、不重合，避免回零后相撞。
  */
#define CORNER_HOME_OFFSET_X_MM       (900.0f)   /**< 回零二段 X 朝中心回收距离 (mm)
                                                 *   四代机双臂：两臂 X 限位各装外侧（臂1 在 +X 端、臂2 在 -X 端），
                                                 *   触发停轴锚 0 后各朝机台中心回收本值，两臂共用、按臂取反
                                                 *   （臂1 -X、臂2 +X）。回零收口时再把账本重锚为 0，
                                                 *   故账本 0 = 限位点朝中心 900mm 的停靠点，两臂仍不重合。
                                                 *   🔴 2026-11-18：300 → 900mm（换规格预设，回零位置尚未实测；
                                                 *   电气接通后按实测回零位置最终确定本值，并同步重标区域表/A4/A1）。
                                                 *   三代机原值 350 = 角落限位到机械中心距离，已随“共尺度对称”作废。 */
#define CORNER_HOME_OFFSET_Y_MM       (15.0f)    /**< 回零第二阶段 Y 轴移动距离 (mm) */
/** 角落回零运动速度 (RPM) — 2026-11-18 换规格后按"线速度不变"拆分 X/Y 两轴。
  * 旧：X/Y 共用 CORNER_HOME_SPEED_RPM=90U，靠旧导程差（X55/Y110mm）自然产生 X82.5 / Y165mm/s。
  * 新：等效导程 X/Y 均 22mm（物理 110mm ÷ 减速比 5:1），一宏无法让两轴跑不同速度 ⇒ 拆成两宏，
  *     按"保原线速度"反算（倍率 X=55/22=2.5、Y=110/22=5.0）：
  *       X：90×2.5 = **225RPM**（@22mm = 82.5mm/s，与旧一致）
  *       Y：90×5.0 = **450RPM**（@22mm = 165.0mm/s，与旧一致）
  *     基准取宏实际值 90（旧注释写的 180 系长期滞后的旧值，已作废）。
  * 上限：X225 < MOTOR_MAX_RPM_X(900)、Y450 < MOTOR_MAX_RPM_Y(800)，均不钳位。
  * 二段不再 ×2U，改用 Y 宏 450（@22mm=165mm/s，与旧二段 X180@55 / Y90@110 的 165mm/s 一致）。
  * 锚零点跑次间离散 ≈ 速度 × 10ms 观察节拍；须配合 MOTOR_MIN_RPM=20 才不被钳回 60。 */
#define CORNER_HOME_SPEED_X_RPM      (225U)   /**< 角落回零一段/二段 X 轴速度 (RPM)，2026-11-18 换规格反算 */
#define CORNER_HOME_SPEED_Y_RPM      (450U)   /**< 角落回零一段/二段 Y 轴速度 (RPM)，2026-11-18 换规格反算 */
#define CORNER_HOME_TIMEOUT_MS        (40000U)   /**< 角落回零超时 (ms)：仅供第1段"向角落找限位"用
                                                 *   （sorting_state_machine.c:2510，起算点 = 进角落回零那一刻的 tick） */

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
    uint8_t cancel_pickup_pending;    /**< 禁抓命中当前料时，等当前对准/测距子动作完成后取消 */
    uint32_t current_sample_timestamp; /**< 当前样品的时间戳（用于队列查找） */
    uint16_t current_sample_sequence;  /**< 当前样品的序列号（用于队列查找） */
    uint8_t zone_foam_required[ZONE_SAMPLE_COUNT]; /**< 各样品区域状态：1=需要珍珠棉，0=跳过 */
    uint8_t current_sample_foam_required; /**< 当前样品锁存状态，防止运行中途命令改写 */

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
     * 1. pause_*      = “当前样品正常收尾后要不要�+�，以及为什么停”
     * 2. estop_*      = “ESTOP 打断后，恢复时要不要补额外收口动作”
     * 3. reset_*      = “当前是否正处于 RESET 恢复链，以及后续 RESET 是否被收紧”
     * 4. track_*      = “TRACK 当前那次拦截计划是否还有效，是否需要重算”
     */
    uint8_t arm_id;                   /**< 本实例负责的臂：0=臂1 1=臂2 */
    uint8_t dev_addr;                 /**< 本实例的协议设备地址：臂1=DEVICE_ADDRESS(0x01)、臂2=0x02
                                       *   所有 ACK/状态上报都带这个地址，上位机据此区分两臂 */
    uint8_t z_prepared;               /**< Z轴是否已准备好 */
    uint8_t vacuum_on;                /**< 真空是否开启 */
    uint8_t pause_pending;            /**< 保留兼容：正常收尾后暂停的业务标志 */
    uint32_t pause_enter_tick;        /**< 即时暂停开始时间，用于恢复时冻结超时计时 */
    uint32_t new_material_buzzer_off_tick; /**< 新物料蜂鸣器关闭截止tick，0=未鸣叫 */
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
#if DUAL_ARM_FIX_ENABLE
    float pending_conveyor_old_speed_mm_s; /**< F4-b：挂起瞬间本实例记录的旧带速(mm/s)。
                                            *  全局 g_conveyor_speed 会被先执行的 arm0 改写，
                                            *  不能留到兑现时再读，否则补推用错速度。 */
#endif
    uint8_t track_replan_pending;     /**< 1=当前 TRACK 那次旧拦截计划已过期，下一拍要重算 */
    uint32_t track_last_plan_tick_ms; /**< 上次生成/更新拦截计划的 tick，用于限频与防抖 */

    /* 各状态的步骤计数器（替代static变量） */
    uint8_t homing_step;              /**< 回零状态步骤 */
    uint8_t homing_sensor_read_step;  /**< 测距回零：传感器读取步骤 (0=未开始, 1=读取中, 2=完成) */
    float homing_calculated_distance; /**< 测距回零：计算出的到上参考点的距离 (mm) */
    uint32_t homing_sensor_start_tick; /**< 测距回零：传感器读取开始时间戳 */
    uint8_t track_step;               /**< 追踪状态内部步骤 */
    uint8_t pickup_step;              /**< 吸附状态步骤 */
    float pickup_z_descent_mm;         /**< PICKUP 测距计算出的Z轴下降距离(mm) */
    uint32_t pickup_measure_start_tick; /**< PICKUP 测距等待/读取起始时间戳 */
    uint8_t pickup_measure_retry_count; /**< PICKUP 测距重试次数 */
    uint8_t premeasure_step;          /**< 拦截前摆放点预测距步骤 */
    uint8_t place_distance_valid;     /**< 摆放点预测距缓存是否有效 */
    uint8_t place_height_refresh_pending; /**< 本次摆放回升后是否需要测距更新区域高度 */
    uint8_t place_step;               /**< 放置状态步骤 */
    float place_z_descent_mm;         /**< 本次摆放使用的Z轴下降距离(mm) */
    uint32_t place_modbus_start_tick; /**< 摆放点预测距读取 Modbus 传感器的时间戳 */
    uint8_t place_retry_count;        /**< 摆放点预测距重试计数（成功后清零） */
    uint8_t getfoam_step;             /**< 取膜状态步骤 */
    float getfoam_z_descent_mm;       /**< 取膜根据 Modbus 测距计算出的 Z 轴下降距离 (mm) */
    uint32_t getfoam_modbus_start_tick; /**< 取膜状态开始读取 Modbus 传感器的时间戳 */
    uint8_t getfoam_retry_count;      /**< 取膜：测距异常重试次数（最大 3 次） */
    float getfoam_last_distance_mm;   /**< 取膜：上一次有效测距值 (mm)，用于突变检测；0.0=尚无有效值 */
    uint8_t getfoam_read_count;       /**< 取膜：累计读到有效值的次数（第一次读数不做突变检测） */
    uint8_t cover_step;               /**< 覆盖状态步骤 */
    uint8_t cover_leapfrog_active;    /**< 1=COVER 蛙跳中：安全门对 XY 豁免 Z 上限位检查，Z 与 XY 并行下降 */
    float cover_leapfrog_advanced_mm; /**< COVER 本次实际提前下降量(mm)：step4 补降 = 总下降 − 本值 */
    float sample_place_z_descent_mm;  /**< 拦截前预测距得到的下降距离，供PLACE/COVER复用 */
    float zone_height_mm[ZONE_SAMPLE_COUNT]; /**< 各样品区域当前缓存的Z轴下降距离(mm) */
    uint8_t zone_height_valid[ZONE_SAMPLE_COUNT]; /**< 各区域是否已完成本次上电后的首次校准 */
    /* 料堆超高预警（2026-10-15）：复测换算下降距离 ≤ 阈值 → 红灯+蜂鸣（只显示 60s）；> 阈值自动解除 */
    uint8_t stack_zone_high[ZONE_SAMPLE_COUNT];     /**< 各区域料堆超高标记："放料并复测"时更新；任一为 1 → 红灯+蜂鸣显示 60s */
    uint32_t stack_alarm_start_tick;                /**< 料堆超高报警计时起点：0=未计时；显示满 60s 后熄灭，报警解除后清零 */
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
    uint32_t full_home_idle_start_tick; /**< RUNNING状态无物料空闲全轴回零计时起点 */
    uint8_t auto_idle_home_resume_running; /**< 180秒空闲自动回零成功后恢复RUNNING */
    uint8_t auto_idle_home_done_for_empty_period; /**< 当前连续无料周期是否已完成自动回零 */
    uint16_t completed_samples_since_z_home; /**< 上次Z单轴回零后已完成的样品数 */
    uint8_t z_only_homing_active; /**< 1=当前正在执行Z轴单轴回零 */
    uint8_t xy_safety_home_active; /**< 1=因XY运动前Z未到上限位而执行的Z轴安全回零 */
    uint32_t xy_safety_home_start_tick; /**< Z安全回零开始时间，用于超时保护 */
    uint8_t xy_safety_resume_sys_state; /**< Z安全回零完成后恢复的系统状态 */
    uint8_t xy_safety_resume_work_state; /**< Z安全回零完成后恢复的工作状态 */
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
  * @brief  初始化分拣系统全局单例（区域表 / 拦截计算器 / 六轴电机底层）
  * @note   上电只调用一次，且必须在所有 SortingStateMachine_Init() 之前。
  */
void SortingStateMachine_GlobalInit(void);

/**
  * @brief  初始化分拣状态机
  * @param  sm: 状态机上下文指针
  * @param  huart: 通信串口句柄
  * @param  arm_id: 本实例负责的臂 0=臂1 1=臂2（必须在 Init 内就定，供真空/执行器初始化用）
  * @retval 无
  */
void SortingStateMachine_Init(SortingStateMachine_t* sm,
                              UART_HandleTypeDef* huart,
                              uint8_t arm_id);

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
/** Read both cached arm states and send one controller heartbeat response. */
HAL_StatusTypeDef SortingStateMachine_SendHeartbeatAll(SortingStateMachine_t *arms,
                                                       const UartFrame_t *frame);
void SortingStateMachine_HandleRivalDeferredState(SortingStateMachine_t* sm,
                                                  uint8_t phase,
                                                  uint8_t motor_id);

/**
  * @brief  添加样品到队列
  * @param  sm: 状态机上下文指针
  * @param  zone_id: 目标区域ID（1~6，一个ID对应一个固定区域）
  * @param  camera_x: 摄像头位置X坐标 (float)
  * @param  orientation_flag: 0=横板，1=竖板（需 PF12 转动控制）
  * @retval 0=成功, 1=队列已满, 2=无效区域
  */
uint8_t SortingStateMachine_AddSample(SortingStateMachine_t* sm, 
                                      uint8_t zone_id, 
                                      float camera_x,
                                      uint8_t orientation_flag);

/**
  * @brief  开始工作
  * @param  sm: 状态机上下文指针
  * @retval 0=成功, 1=状态不允许
  */
uint8_t SortingStateMachine_Start(SortingStateMachine_t* sm);

/**
  * @brief  轮询 XL9555 P10/P11/P12 物理按键
  * @note   按键低电平有效，内部完成消抖和按下沿触发。
  */
void SortingStateMachine_ProcessPhysicalButtons(SortingStateMachine_t* sm);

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
  * @brief  登记整机复位请求（两臂都回零）
  * @param  sm: 状态机上下文指针
  * @retval 0=请求已受理或已合并到本轮, 1=参数无效
  */
uint8_t SortingStateMachine_Reset(SortingStateMachine_t* sm);
/** Call once per cycle from the state-machine task, before either arm Run(). */
void SortingStateMachine_ProcessResetAll(void);
/** RAM-only final gate for homing PWM; rejects cancelled or out-of-order starts. */
uint8_t SortingStateMachine_CanStartHomingAxis(MotorAxis_t axis);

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
/* Shared direction hardware failure: stop all pulses before fault reporting. */
void SortingStateMachine_ForceDirectionFault(void);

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
  * @param  axis: 接受 X1/Y1/X2/Y2（四代机双臂）
  * @retval 1=合法, 0=非法
  * @note   用于处理同臂X/Y同时高电平时的组合判定，避免把正常并行到位误判为故障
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
 * @brief  机械臂数量（四代机双臂）
 * @note   宏本体已上移到 production_types.h（production_motor.c 也要用），此处仅保留说明。
 */

/**
 * @brief  全局分拣状态机实例数组(在main.c中定义)
 * @note   [0]=臂1（arm_id=0），[1]=臂2（arm_id=1），两实例均进入运行循环。
 */
extern SortingStateMachine_t g_state_machine[ARM_COUNT];

#ifdef __cplusplus
}
#endif

#endif /* __SORTING_STATE_MACHINE_H__ */
