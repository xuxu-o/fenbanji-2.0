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
#include "sorting_state_machine.h"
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
static void ResetZReferenceContext(uint8_t arm);
static void ArmZSpeedOverride(uint8_t arm, uint16_t rpm);
static void RecordZReferenceFault(uint8_t arm, ZReferenceFaultReason_t reason);
static uint8_t IsZUpperReferenceReleasedStable(uint8_t arm);
static uint8_t HasConflictingZReferenceLevel(uint8_t arm);
static void ZRefDebugLogStart(uint8_t arm,
                              const char* action,
                              float current_z,
                              float target_mm,
                              float distance_mm,
                              float correction_budget_mm,
                              float release_window_mm,
                              uint32_t release_window_pulses);
static void ZRefDebugLogState(uint8_t arm, const char* tag);

/* --------------------------------------------------------------------------
 * 四代机双臂：Z 参考按 arm 取轴/引脚
 * 臂1: Z1(AXIS_Z1) + P05 上限位 / P01 下限位
 * 臂2: Z2(AXIS_Z2) + P06 上限位 / P14 下限位
 * 两臂上下限位语义完全对称（限位高电平=未触发，读 Pin 返回真=触发）。
 * -------------------------------------------------------------------------- */
static inline uint8_t ArmSanitize(uint8_t arm) {
    return (arm < (uint8_t)ARM_COUNT) ? arm : 0U;
}

static inline MotorAxis_t ZMotorAxis(uint8_t arm) {
    return AxisOf(ArmSanitize(arm), MOTOR_AXIS_Z1);
}

static inline Axis_ID_t ZAxisId(uint8_t arm) {
    return (Axis_ID_t)ZMotorAxis(arm);
}

static inline uint16_t ZUpperBit(uint8_t arm) {
    return (ArmSanitize(arm) != 0U) ? XL9555_BIT_Z2_UPPER : XL9555_BIT_Z_UPPER;
}

static inline uint16_t ZLowerBit(uint8_t arm) {
    return (ArmSanitize(arm) != 0U) ? XL9555_BIT_Z2_LOWER : XL9555_BIT_Z_LOWER;
}

static inline uint16_t ZUpperPin(uint8_t arm) {
    return (ArmSanitize(arm) != 0U) ? Z2_UPPER_Pin : Z_REF_UPPER_Pin;
}

static inline uint16_t ZLowerPin(uint8_t arm) {
    return (ArmSanitize(arm) != 0U) ? Z2_LOWER_Pin : Z_REF_LOWER_Pin;
}

/** @brief 读该臂 Z 上限位：1=已触发（低电平有效，与 XL9555_ReadPin 语义一致） */
static inline uint8_t ZIsUpperActive(uint8_t arm) {
    return XL9555_ReadPin(ZUpperBit(arm)) ? 1U : 0U;
}

/** @brief 读该臂 Z 下限位：1=已触发 */
static inline uint8_t ZIsLowerActive(uint8_t arm) {
    return XL9555_ReadPin(ZLowerBit(arm)) ? 1U : 0U;
}

/** @brief 该臂 Z 轴的完成标志位（臂1=MOTOR_DONE_Z，臂2=MOTOR_DONE_Z2） */
static inline uint8_t ZDoneMask(uint8_t arm) {
    return (uint8_t)(1U << (uint8_t)ZMotorAxis(arm));
}

/* 将逻辑坐标方向转换为实际电机方向。Y 轴现场安装方向与坐标定义相反，
 * 只反转物理下发方向，位置账本和上层坐标仍保持逻辑正负不变。
 * 四代机双臂：臂2 Y 电机与臂1 镜像安装（已现场确认），Y2 同样需要反转，
 * 否则臂2 的 +Y 会被下发成 -Y。 */
static Motor_Direction_t LogicalDirectionToMotorDirection(MotorAxis_t axis,
                                                          Motor_Direction_t logical_dir) {
    if (axis == MOTOR_AXIS_Y1 || axis == MOTOR_AXIS_Y2) {
        return (logical_dir == MOTOR_DIR_CW) ? MOTOR_DIR_CCW : MOTOR_DIR_CW;
    }
    return logical_dir;
}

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

static const char* ZRefTargetName(ZRefTarget_t target);
static const char* ZRefStateName(ZRefSearchState_t state);

/* Private variables ---------------------------------------------------------*/

/** @brief 轴当前坐标(mm) - 六轴数组（臂1 XYZ + 臂2 XYZ，索引与 MotorAxis_t 对齐） */
static float axis_position[MOTOR_AXIS_MAX] = {0.0f, 0.0f, 0.0f};

/* 双臂坐标标定表（P2）：X机台 = s·x_arm + b。
 * 2026-11-21 现场实测（仅 X 侧）：b_x 臂1=+320 / 臂2=-320，s_x=s_y=+1；b_y 待标定。
 * 反求口径：b_i = 机台X − s_x·x_arm（机台X 取视觉口径 camera_x + VISION_X_ORIGIN_OFFSET_MM），
 *          自动包含回零停靠回收 CORNER_HOME_OFFSET_X_MM（当前 900mm）与传动误差。
 * ⚠️ b 与 900 死绑：900 一改，b 须按 b1'=b1-(h-900)、b2'=b2+(h-900) 平移，或重测。
 * 🔴 闸② ARM_COORD_ENABLE 已于 2026-11-22 13:25 改为 **1** ⇒ **本表现已参与运算**：
 *    X 方向 `x_arm = (X机台 − b_x)/s_x` 真实生效（臂1 账本 = X−320、臂2 账本 = X+320）；
 *    Y 方向因 `b_y=0`、`s_y=+1`，`(Y机台−0)/+1` 数学上仍是恒等 ⇒ **Y 上暂无实际效果**，
 *    要让 Y 真正换算须先实测 `b_y`（见实施清单 §10.22.7）。
 *    ⚠️ `b_x` 若填错会直接造成横向系统性偏移，不报错、不告警。
 * 只写内存、不持久化；Production_Motor_Init() 不清本表，避免覆盖在线写入值。 */
static ArmCoordCalib_t g_arm_calib[ARM_COUNT] = {
    { 320.0f, 0.0f, +1, +1},   /* 臂1：b_x=+320（实测），b_y 待标定 TODO */
    {-330.0f, 0.0f, +1, +1},   /* 臂2：b_x=-330，b_y 待标定 TODO */
};
static uint8_t g_arm_calib_written[ARM_COUNT] = {1U, 1U};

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

/** @brief Z轴单次运动临时速度覆盖（按臂独立：并行回零时两臂互不覆盖） */
static uint8_t z_speed_override_active[ARM_COUNT] = {0U};
static uint16_t z_speed_override_rpm[ARM_COUNT] = {0U};

/** @brief Z轴"强覆盖"速度（在 SelectMoveSpeedPolicy 里优先生效，不会被按距分档覆盖）
  * @note  为什么需要它：上面的 z_speed_override_* 是在 StartRelativeMoveInternal 里先于
  *        Production_Motor_SelectMoveSpeedPolicy 被消费的，Z 轴在非参考搜索态下会被按距分档
  *        再写一次 ⇒ 那个覆盖实际上是**死档**（放料/取棉的 MOTOR_RPM_Z_FAST 一直没生效）。
  *        本机制把判定挪进策略函数内部并优先返回，供"取棉后前 20mm 慢抬"这类场景使用；
  *        调用方必须在本次运动下发后立刻 Clear，避免影响后续按距分档与估时口径。 */
static uint8_t  z_speed_ex_active[ARM_COUNT] = {0U};
static uint16_t z_speed_ex_rpm[ARM_COUNT] = {0U};

/** @brief 电机完成标志（临时，待状态机模块实现后移除） */
static uint8_t motor_done_flags = MOTOR_DONE_ALL6;

/** @brief XY 参考搜索上下文（仅 X/Y 使用，索引与 MotorAxis_t 对齐） */
static XYRefSearchContext_t xy_ref_ctx[MOTOR_AXIS_MAX] = {0};

/** @brief Z 轴参考搜索上下文（四代机双臂：按 arm 索引，两臂可并行搜索） */
static ZRefSearchContext_t z_ref_ctx[ARM_COUNT] = {0};

/** @brief 最近一次 Z 参考故障原因（按臂独立） */
static ZReferenceFaultReason_t z_ref_fault_reason[ARM_COUNT] = {Z_REF_FAULT_NONE};

/** @brief COVER 蛙跳标志：1=Z 与 XY 并行下降期间，XY 安全门豁免 Z 上限位检查。
  *        声明放在文件顶部静态变量区，确保 MoveRelative 里（前部）能先于使用可见。 */
#if DUAL_ARM_FIX_ENABLE
/* F2：蛙跳豁免按臂隔离。单臂时代一个全局标志就够；双臂下若共用，
 * 臂1 COVER 期间会替臂2 打开「XY 运动前 Z 必须在上限位」的安全门。 */
static uint8_t cover_leapfrog_active[ARM_COUNT] = {0U, 0U};
#else
static uint8_t cover_leapfrog_active = 0U;
#endif

/* -------------------------------------------------------------------------- */
/*                         X/Y 三段速策略（按行程分档）                          */
/* -------------------------------------------------------------------------- */

/* 2026-09-27 用户指定：X/Y 都改成三段速，按"本次行程绝对值"选档。
 * 🔴 2026-10-01 现场只改 **X 轴**，当日共六轮：
 *     350/500/600 → 400/550/700 → 400/600/800 → 350/550/750 → 320/520/720
 *     → **400 / 600 / 800 RPM（把第四、五轮的降速全部撤回）**；10-07 再调 600/800→550/750。
 *     🔴 2026-10-08 用户要求 **X/Y 限速 <500mm/s**：X 2/3 段 550/750→**543**（≈499.3mm/s）、
 *        Y 三档 300/450/500→**271**（≈498.4mm/s）；X 1 段 400（≈367.8mm/s）未超、不动。
 *     ⇒ 2/3 段从"X/Y 共用宏"拆成**每轴独立**。
 *     🔴 2026-10-08 再改：用户要求 **X/Y 运动最高速度 = 400mm/s**（原 543/271 ≈ 499.3/498.4mm/s）：
 *        X 2/3 段 543→**435**（=400.0mm/s）；Y 三档（含 1 段基准）271→**217**（≈399.1mm/s，
 *        218→400.9 超限故取 217）；X 1 段 400（≈367.8mm/s）本就 <400、不动。
 *     🔴 2026-10-08 三改：用户要求 **X/Y 运动最高速度 = 200mm/s，且"全部统一"**：
 *        X 1 段 400→**217**、X 2/3 段 435→**217**（≈199.5mm/s）；Y 三档 217→**108**（≈198.6mm/s）。
 *        ⇒ 当时 X/Y 三档**同速**（217 / 108 RPM）。218(X)/109(Y) 均 →200.5mm/s 超限。
 *     🔴 2026-10-11 四改：用户要求 **最高档 600mm/s、逐级递减 75**（只改 XY）：
 *        3 段 = 600、2 段 = 525、1 段 = 450 mm/s：
 *        X 1 段 217→**489**（≈449.7）、X 2 段 217→**570**（≈524.1）、X 3 段 217→**652**（≈599.5）；
 *        Y 1 段 108→**244**（≈448.7）、Y 2 段 108→**285**（≈524.1）、Y 3 段 108→**326**（≈599.5）。
 *        取整一律"不上穿目标"：X 490/653、Y 245/327 都会超（450.6/600.5/450.6/601.4），故各退 1 转。
 *     ⏪ 2026-10-11 五改（回退）：用户要求**回退到 2026-10-08 的 400mm/s 那版**：
 *        X 1 段 → **400**（≈367.8mm/s）、X 2/3 段 → **435**（=400.0mm/s）；
 *        Y 1/2/3 段 → **217**（≈399.1mm/s）。上面"四改"的 600/525/450 整体撤回。
 *     🔁 2026-10-11 六改（取消回退）：用户要求**恢复成 600 那一版**（＝上面的"四改"状态）：
 *        X 1 段 → **489**、X 2 段 → **570**、X 3 段 → **652**；
 *        Y 1 段 → **244**、Y 2 段 → **285**、Y 3 段 → **326**（mm/s ≈449.7 / 524.1 / 599.5）。
 *     🔴 2026-10-12 七改：用户要求 **X 最高档 700mm/s、逐级递减 75**（**只改 X，Y 不动**）：
 *        X 1 段 489→**598**（≈549.9）、X 2 段 570→**679**（≈624.4）、X 3 段 652→**761**（≈699.8）；
 *        Y 保持 1/2/3 段 = **244 / 285 / 326**（≈448.7 / 524.1 / 599.5）不变。
 *        取整一律"不上穿目标"：X 761 后 762→700.7 超；679 后 680→625.3 超；598 后 599→550.8 超。
 *     ⇒ X 的 3 段 800RPM 需要 `MOTOR_MAX_RPM_X ≥ 800`，上限已一路抬到 **800**
 *       （476 → 500 → 600 → 700 → 800）；800 是**临界值**（判据 `rpm > max` 才钳，刚好不被钳）。
 *     🎯 **第四/五轮降速的原因已查明（10-01 23:12）**：**不是脉冲频率问题**，而是
 *        **结构故障：X 轴传动齿轮 + 同步带一直抖动/打滑**。
 *        这正好解释"逐次累积漂移" —— **编码器在电机轴上，齿轮/同步带打滑闭环看不见**，
 *        而主控账本记的是"发出的脉冲" ⇒ 两边都不知道，误差单向累积、且不会报警。
 *        ⇒ 既已定位到机械，**速度撤回原值**。
 *        ⚠️ **齿轮/同步带修好之前，高速下打滑会更严重 ⇒ 漂移还会回来。**
 *     🔴 2026-10-16 八改：用户要求 **X 最高档 800mm/s、Y 最高档 550mm/s**（X 提速、Y 降速）：
 *        X 1 段 654→**709**（≈649.9）、X 2 段 736→**790**（≈724.2）、X 3 段 818→**872**（≈799.4）；
 *        Y 1 段 272→**218**（≈399.7）、Y 2 段 313→**259**（≈474.8）、Y 3 段 354→**300**（≈550.0）。
 *        取整一律"不上穿目标"：X 873→800.3 超；Y 301→551.8 超。X 3 段 872RPM 超旧上限 850，
 *        故 `MOTOR_MAX_RPM_X` 抬到 **900**（判据 `rpm > max` 才钳，872 不被钳）。
 *
 *     行程 < 300mm            → 1 段 = X 709 / Y 272 RPM（X≈649.9 / Y≈498.7 mm/s）
 *     300mm ≤ 行程 < 500mm    → 2 段 = X 790 / Y 313 RPM（X≈724.2 / Y≈573.8 mm/s）
 *     行程 ≥ 500mm            → 3 段 = X 872 / Y 354 RPM（X≈799.4 / Y≈649.0 mm/s）
 * 边界口径：正好 300mm 落 2 段，正好 500mm 落 3 段。
 * 🔴 2026-10-23 阈值下移 400/600→300/500：纯把"本就在跑的 2/3 段速"用给更多中长行程，
 *    不抬任何极速、不加冲击，风险最低。
 * ⚠️ X 各档脉冲频率：709→37.8k、790→42.1k、872→**46.5kHz**。 */
#define XY_SPEED_TIER2_DISTANCE_MM  300.0f  /* 2026-10-23 阈值下移：400→300，更多中行程上 2 段速 */
#define XY_SPEED_TIER3_DISTANCE_MM  500.0f  /* 2026-10-23 阈值下移：600→500，更多长行程上 3 段速 */
/* 2026-11-25：两臂X/Y按本轴行程选800/850/900mm/s，分界仍为300/500mm。
 * 145脉冲/mm、3200脉冲/圈换算后取不超过目标速度的RPM：2175/2310/2446。
 * 最高档STEP频率约130.45kHz，低于现有200kHz保护上限。 */
#define X_SPEED_TIER2_RPM           2310U   /**< X 轴 2 段 ≈850mm/s */
#define X_SPEED_TIER3_RPM           2446U   /**< X 轴 3 段 ≈900mm/s */
#define Y_SPEED_TIER2_RPM           2310U   /**< Y 轴 2 段 ≈850mm/s */
#define Y_SPEED_TIER3_RPM           2446U   /**< Y 轴 3 段 ≈900mm/s */

/** @brief 按距分段总开关：1=启用三段速，0=一律用 1 段（基准）速度。
  *        加速度始终不受影响（起步频率独立于速度档）。 */
#define XY_SPEED_TIER_ENABLED       1

/**
  * @brief  获取指定轴的生产基准转速（1 段速锚点）
 * @note   X/Y 使用生产基准转速；Z 轴由本次移动距离分档选速。
  */
static uint16_t ProductionBaseRpm(MotorAxis_t axis) {
    /* 按轴类判断（含 X2/Y2），臂2 与臂1 共用同一套生产基准转速 */
    if (MotorIsXAxis(axis)) { return MOTOR_PROD_BASE_RPM_X; }
    if (MotorIsYAxis(axis)) { return MOTOR_PROD_BASE_RPM_Y; }
    return MOTOR_RPM_Z;
}

/** @brief 取该轴的 2 段 / 3 段转速（X、Y 各自独立；按轴类判断，覆盖 X2/Y2） */
static uint16_t XYSpeedTier2Rpm(MotorAxis_t axis) {
    return MotorIsXAxis(axis) ? X_SPEED_TIER2_RPM : Y_SPEED_TIER2_RPM;
}

static uint16_t XYSpeedTier3Rpm(MotorAxis_t axis) {
    return MotorIsXAxis(axis) ? X_SPEED_TIER3_RPM : Y_SPEED_TIER3_RPM;
}

/**
  * @brief  X/Y 按行程取三段速档位
  * @param  axis: 轴
  * @param  abs_dist_mm: 本次行程绝对值
  * @retval 目标 RPM
  */
static uint16_t XYSpeedRpmForDistance(MotorAxis_t axis, float abs_dist_mm) {
    if (abs_dist_mm < XY_SPEED_TIER2_DISTANCE_MM) {
        return ProductionBaseRpm(axis);
    }
    if (abs_dist_mm < XY_SPEED_TIER3_DISTANCE_MM) {
        return XYSpeedTier2Rpm(axis);
    }
    return XYSpeedTier3Rpm(axis);
}

/** @brief 判断给定 RPM 是否属于"本轴"的三段速档位（用于"是否处于生产态"判定）
  *        必须把三档都列全：否则长距留下的 3 段速会被误判成专用值而卡住。 */
static uint8_t XYIsProductionTierRpm(MotorAxis_t axis, uint16_t rpm) {
    return (uint8_t)((rpm == ProductionBaseRpm(axis)) ||
                     (rpm == XYSpeedTier2Rpm(axis)) ||
                     (rpm == XYSpeedTier3Rpm(axis)));
}

/**
  * @brief  Z 轴按行程取三段速档位
  * @param  abs_dist_mm: 本次行程绝对值
  * @retval 目标 RPM
 * @note   🔴 2026-10-23 提速：Z 最高 645mm/s → 三档 **378 / 449 / 520 RPM**（≈469/557/645 mm/s）。
 *         **距离分界 2026-10-23 下移 150/300 → 120/250**（更早让中长行程上高档，同 XY 策略）。
 *         历史：150/250/300（原始全速档）→ 75/125/150（半速档）→ 100/150/175
 *               → 150/175/200 → 200/250/300 → 250/300/350 → 250/350/400 → 320/380/440
 *               → **378/449/520（当前）**。
 *         🚨 **3 段 520RPM 超原 `MOTOR_MAX_RPM_Z`(500)**，故已把上限抬到 **550** 留余量。
 *            （Z 的保护天花板历史上一直没动，本次是首次因提速而抬升，抬前请确认驱动器/电机能力。）
 *         ⚠️ 本函数同时被 `Intercept_GetZDescentTimeMs()`（经 SelectMoveSpeedPolicy）调用，
 *            但**L 不会因此变化**：20mm 这种短行程走的是"三角形"分支（加速度相位先耗尽），
 *            三角形下峰值由 accel:decel 比例决定、与目标 RPM 无关。
 *            转速只在"行程足够长、能爬到巡航"时才起作用（Z 约 >141mm）。
 * 换算（PPM Z 43）：378/449/520RPM ≈ **469 / 557 / 645 mm/s**。
 */
static uint16_t ProductionZRpmForDistance(float abs_dist_mm) {
    if (abs_dist_mm < 120.0f) {
        return 378U;
    }
    if (abs_dist_mm < 250.0f) {
        return 449U;
    }
    return 520U;
}

/**
 * @brief  按距选速：X/Y 三段速（<300/300~500/>=500mm）；Z 按 120/250mm 分三档
 * @param  axis: 电机轴枚举
 * @param  abs_dist_mm: 本次行程绝对值 (mm)
 * @retval 无
 * @note   Z参考搜索使用专用回零速度，不受生产分档影响；X/Y仅在当前速度处于生产态（三段速中的任一档）时才切换，
 *         回零/慢搜等已设专用低速的链路不受影响。
  *         估时入口（拦截计算）与实跑入口（运动启动）共用本函数，
  *         保证 Axis_EstimateMoveTimeMs 与 Axis_MovePulses 同口径。
  */
void Production_Motor_SelectMoveSpeedPolicy(MotorAxis_t axis, float abs_dist_mm) {
    uint16_t cur;

    if (axis >= MOTOR_AXIS_MAX) {
        return;
    }

    /* Z 参考搜索使用自己的专用速度，不能被生产按距分档覆盖。 */
    if (MotorIsZAxis(axis)) {
        uint8_t arm = (axis >= MOTOR_AXIS_X2) ? 1U : 0U;
        Axis_ID_t zid = (Axis_ID_t)axis;

        if (z_ref_ctx[arm].active) {
            return;
        }
        /* 显式"强覆盖"优先（取棉慢抬等单次运动），下发后由调用方 Clear */
        if (z_speed_ex_active[arm] != 0U) {
            Axis_SetSpeed_RPM(zid, z_speed_ex_rpm[arm]);
            Axis_SetRampBoost(zid, 0U);
            return;
        }
        Axis_SetSpeed_RPM(zid, ProductionZRpmForDistance(abs_dist_mm));
        Axis_SetRampBoost(zid, 0U);
        return;
    }

    cur = Axis_GetSpeed_RPM((Axis_ID_t)axis);

    /* 非生产态速度（回零角落搜索/慢搜/软回零钉住值/Z爬行专用值等）不干预；
     * 三段速里任意一档都算"生产态"，否则上一次长距留下的 3 段速会被误判成专用值而卡住。 */
    if (!XYIsProductionTierRpm(axis, cur)) {
        return;
    }

#if XY_SPEED_TIER_ENABLED
    Axis_SetSpeed_RPM((Axis_ID_t)axis, XYSpeedRpmForDistance(axis, abs_dist_mm));
#else
    /* 分段暂时关闭：一律钉回 1 段速，估时与实跑同口径 */
    (void)abs_dist_mm;
    Axis_SetSpeed_RPM((Axis_ID_t)axis, ProductionBaseRpm(axis));
#endif
    Axis_SetRampBoost((Axis_ID_t)axis, 0U);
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
/* --------------------------------------------------------------------------
 * 方向写失败上报：方向 DIR 写入 XL9555 失败时，把本臂锁进故障态并上报上位机。
 * 复用状态机既有故障链路（急停 + 锁 ERROR + 经 0xF0 状态帧上报 alarm_code）。
 * -------------------------------------------------------------------------- */
static void ReportDirectionWriteFault(MotorAxis_t axis) {
    (void)axis;
    SortingStateMachine_ForceDirectionFault();
}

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

    if (MotorIsZAxis(axis)) {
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

    /* XY运动前必须确认本臂Z已经回到上参考限位；由上层状态机负责启动安全回零。
     * COVER 蛙跳期间豁免：Z 与 XY 并行下降，Z 已脱离上限位是预期行为。 */
    if (MotorIsXAxis(axis) || MotorIsYAxis(axis)) {
        uint8_t xy_arm = (axis >= MOTOR_AXIS_X2) ? 1U : 0U;

        if (
#if DUAL_ARM_FIX_ENABLE
            !cover_leapfrog_active[xy_arm] &&
#else
            !cover_leapfrog_active &&
#endif
            (Production_Motor_IsZReferenceActive(xy_arm) ||
             !ZIsUpperActive(xy_arm))) {
            taskENTER_CRITICAL();
            motor_done_flags |= (1U << axis);
            taskEXIT_CRITICAL();
            pending_move[axis] = 0.0f;
            target_position[axis] = axis_position[axis];
            return MOTOR_Z_NOT_SAFE;
        }
    }

    new_target = axis_position[axis] + distance_mm;

    switch (axis) {
        case MOTOR_AXIS_X1:
        case MOTOR_AXIS_X2:
            min_pos = MIN_POSITION_X_MM;
            max_pos = MAX_POSITION_X_MM;
            break;
        case MOTOR_AXIS_Y1:
        case MOTOR_AXIS_Y2:
            min_pos = MIN_POSITION_Y_MM;
            max_pos = MAX_POSITION_Y_MM;
            break;
        case MOTOR_AXIS_Z1:
        case MOTOR_AXIS_Z2:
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
        if (!(MotorIsZAxis(axis) &&
              z_ref_ctx[(axis >= MOTOR_AXIS_X2) ? 1U : 0U].active)) {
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
    dir = LogicalDirectionToMotorDirection(axis, dir);
    abs_dist = fabsf(distance_mm);
    pulses = Distance_mm_To_Pulses(abs_dist, (Axis_ID_t)axis, dir);

    if (use_const_speed == 1U) {
        status = Axis_MovePulsesConstSpeed((Axis_ID_t)axis, pulses, dir, const_rpm);
    } else if (use_const_speed == 2U) {
        /* Homing speed is carried by this move, never selected from production tiers. */
        status = Axis_MovePulsesWithSpeed((Axis_ID_t)axis, pulses, dir, const_rpm);
    } else {
        if (MotorIsZAxis(axis)) {
            uint8_t z_arm = (axis >= MOTOR_AXIS_X2) ? 1U : 0U;
            Axis_ID_t zid = (Axis_ID_t)axis;

            if (z_speed_override_active[z_arm]) {
                Axis_SetSpeed_RPM(zid, z_speed_override_rpm[z_arm]);
                z_speed_override_active[z_arm] = 0U;
                z_speed_override_rpm[z_arm] = 0U;
            } else {
                Axis_SetSpeed_RPM(zid, MOTOR_RPM_Z);  // 统一速度，不再区分上下
            }
        }

        /* 按距选速：X/Y使用1倍/1.5倍档，Z按距离分四档；参考搜索期间由专用速度接管 */
        Production_Motor_SelectMoveSpeedPolicy(axis, abs_dist);

        status = Axis_MovePulses((Axis_ID_t)axis, pulses, dir);
    }

    if (status != MOTOR_OK) {
        if (status == MOTOR_BUSY) {
            return MOTOR_BUSY;
        }
        if (status == MOTOR_DIR_WRITE_FAIL) {
            /* 方向未确认：该轴禁止发脉冲，锁本臂故障并上报 0x70 */
            ReportDirectionWriteFault(axis);
        }
        if (MotorIsZAxis(axis)) {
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

        /* 六轴底层驱动：初始化 / 常驻使能 / 完成回调一次做完。
         * Axis_Enable 只置软件 enabled 标志（硬件无 EN 线）；缺失时
         * Axis_MovePulses 返回 MOTOR_NOT_ENABLED，Z点动会被立即判故障锁存。 */
        for (uint8_t a = 0U; a < (uint8_t)AXIS_COUNT; a++) {
            Axis_Init((Axis_ID_t)a);
            Axis_Enable((Axis_ID_t)a);
            Axis_RegisterCallback((Axis_ID_t)a, axis_done_callback_common);
        }

        /* 默认速度：两臂同型号，按轴类给同一组基准 RPM（与三代机口径一致）。
         * Z 保留上升档，下降档在底层按方向切换。 */
        Axis_SetSpeed_RPM(AXIS_X1, MOTOR_PROD_BASE_RPM_X);
        Axis_SetSpeed_RPM(AXIS_Y1, MOTOR_PROD_BASE_RPM_Y);
        Axis_SetSpeed_RPM(AXIS_Z1, MOTOR_RPM_Z_UP);
        Axis_SetSpeed_RPM(AXIS_X2, MOTOR_PROD_BASE_RPM_X);
        Axis_SetSpeed_RPM(AXIS_Y2, MOTOR_PROD_BASE_RPM_Y);
        Axis_SetSpeed_RPM(AXIS_Z2, MOTOR_RPM_Z_UP);

        axis_initialized = 1;
    }

    motor_done_flags = MOTOR_DONE_ALL6;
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
    for (uint8_t arm = 0U; arm < (uint8_t)ARM_COUNT; arm++) {
        ResetZReferenceContext(arm);
    }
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

Motor_Status_t Production_Motor_MoveRelativeWithSpeed(MotorAxis_t axis,
                                                    float distance_mm, uint16_t rpm) {
    if (axis >= MOTOR_AXIS_MAX || rpm == 0U) return MOTOR_INVALID_PARAM;
    return StartRelativeMoveInternal(axis, distance_mm, 2U, rpm);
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
    dir = LogicalDirectionToMotorDirection(axis, dir);
    float abs_dist = fabsf(distance);
    uint32_t pulses = Distance_mm_To_Pulses(abs_dist, (Axis_ID_t)axis, dir);

    if (MotorIsZAxis(axis)) {
        uint8_t z_arm = (axis >= MOTOR_AXIS_X2) ? 1U : 0U;
        Axis_ID_t zid = (Axis_ID_t)axis;

        if (z_speed_override_active[z_arm]) {
            Axis_SetSpeed_RPM(zid, z_speed_override_rpm[z_arm]);
            z_speed_override_active[z_arm] = 0U;
            z_speed_override_rpm[z_arm] = 0U;
        } else {
            Axis_SetSpeed_RPM(zid, MOTOR_RPM_Z);  // 统一速度，不再区分上下
        }
    }

    /* 启动本轴运动 */
    Motor_Status_t status = Axis_MovePulses((Axis_ID_t)axis, pulses, dir);

    if (status != MOTOR_OK) {
        if (status == MOTOR_BUSY) {
            return MOTOR_BUSY;
        }
        if (status == MOTOR_DIR_WRITE_FAIL) {
            ReportDirectionWriteFault(axis);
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
  * @brief  两臂六轴并行归零（仅供 Shell HOME 调试口使用）
  * @note   产线正式回零由状态机按臂驱动，不走本函数。
  */
void Production_Motor_HomeAll(void) {
    Production_Motor_Home(MOTOR_AXIS_X1);
    Production_Motor_Home(MOTOR_AXIS_Y1);
    Production_Motor_Home(MOTOR_AXIS_Z1);
    Production_Motor_Home(MOTOR_AXIS_X2);
    Production_Motor_Home(MOTOR_AXIS_Y2);
    Production_Motor_Home(MOTOR_AXIS_Z2);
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

        Axis_EmergencyStop((Axis_ID_t)axis);

        /* 仅Z轴需要关闭使能 */
        if (MotorIsZAxis((MotorAxis_t)axis)) {
            Production_Motor_FinishVertical((MotorAxis_t)axis);
        }
    }

    resume_prepare_flags = 0;
    for (uint8_t i = 0; i < MOTOR_AXIS_MAX; i++) {
        resume_prepare_timestamp[i] = 0;
    }
}

#if DUAL_ARM_FIX_ENABLE
/**
  * @brief  只停止指定臂的 X/Y/Z 三轴（本臂业务中止用，不打断对臂）
  * @note   F1 修复：单臂时代的 AbortCurrentSample / XYRefAbortAutoMaint 调的是
  *         EmergencyStop()（停全部 6 轴），而 Axis_EmergencyStop 不走完成回调、
  *         motor_done_flags 不会置位，对臂若在 WaitMultiAxis 上会永久等待。
  *         这里改用 StopAxis()（本文件 :753 显式置 done 标志），且只遍历本臂 3 轴。
  *         FreezeProgress 回填与 EmergencyStop 完全一致，保证账本已走距离不丢；
  *         但不置 resume_flags、不清 resume_prepare_*，本臂中止不需要续跑语义。
  */
void Production_Motor_StopArm(uint8_t arm) {
    uint8_t i;
    MotorAxis_t axis;
    uint32_t current_pulses;
    uint32_t target_pulses;

    if (arm >= ARM_COUNT) {
        return;
    }

    for (i = 0U; i < 3U; i++) {
        axis = AxisOf(arm, (MotorAxis_t)i);
        current_pulses = 0U;
        target_pulses = 0U;

        if (Axis_FreezeProgress((Axis_ID_t)axis, &current_pulses, &target_pulses)) {
            if (target_pulses > 0U && current_pulses > 1U) {
                float completed_ratio = (float)(current_pulses - 1) / (float)target_pulses;
                float completed_distance = pending_move[axis] * completed_ratio;
                axis_position[axis] += completed_distance;
                pending_move[axis] -= completed_distance;
            }
        }

        Production_Motor_StopAxis(axis);

        /* 仅 Z 轴需要关闭使能（与 EmergencyStop 一致） */
        if (MotorIsZAxis(axis)) {
            Production_Motor_FinishVertical(axis);
        }
    }
}
#endif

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
            /* 本轴的臂号：Z 恢复链要用它定位 z_ref_ctx[] 与故障记录 */
            uint8_t z_arm = (axis >= MOTOR_AXIS_X2) ? 1U : 0U;

            /* 仅Z轴需要垂直轴准备阶段（有刹车） */
            if (MotorIsZAxis((MotorAxis_t)axis)) {
                if (!(resume_prepare_flags & (1 << axis))) {
                    Motor_Status_t status = Production_Motor_PrepareVertical((MotorAxis_t)axis);
                    if (status != MOTOR_OK) {
                        RecordZReferenceFault(z_arm, Z_REF_FAULT_RESUME_PREPARE_FAILED);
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
                        RecordZReferenceFault(z_arm, Z_REF_FAULT_RESUME_PREPARE_TIMEOUT);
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
                    if (MotorIsZAxis((MotorAxis_t)axis)) {
                        RecordZReferenceFault(z_arm, Z_REF_FAULT_RESUME_MOVE_START_FAILED);
                        Production_Motor_FinishVertical((MotorAxis_t)axis);
                    }
                    ClearAxisResumeState((MotorAxis_t)axis);
                    return 1U;
                }
            } else {
                ZRefSearchContext_t* zctx = &z_ref_ctx[z_arm];

                if (MotorIsZAxis((MotorAxis_t)axis) &&
                    zctx->active &&
                    (zctx->state == Z_REF_SEARCH_MAIN_MOVE ||
                     zctx->state == Z_REF_SEARCH_LEAVING_UPPER)) {
                    zctx->state = Z_REF_SEARCH_START_CORRECTION;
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

/* ============================================================================
 * 双臂坐标标定层实现（P2）：纯函数，不读写 axis_position[]、不碰电机
 * ============================================================================ */
static const ArmCoordCalib_t* ArmCalibOf(uint8_t arm) {
    return &g_arm_calib[(arm < (uint8_t)ARM_COUNT) ? arm : 0U];
}

float Production_Motor_ArmXToMachine(uint8_t arm, float x_arm) {
    const ArmCoordCalib_t* c = ArmCalibOf(arm);
    return (float)c->x_sign * x_arm + c->x_origin_mm;
}

float Production_Motor_ArmYToMachine(uint8_t arm, float y_arm) {
    const ArmCoordCalib_t* c = ArmCalibOf(arm);
    return (float)c->y_sign * y_arm + c->y_origin_mm;
}

float Production_Motor_MachineXToArm(uint8_t arm, float x_machine) {
    const ArmCoordCalib_t* c = ArmCalibOf(arm);
    return (x_machine - c->x_origin_mm) / (float)c->x_sign;
}

float Production_Motor_MachineYToArm(uint8_t arm, float y_machine) {
    const ArmCoordCalib_t* c = ArmCalibOf(arm);
    return (y_machine - c->y_origin_mm) / (float)c->y_sign;
}

uint8_t Production_Motor_SetArmCalib(uint8_t arm, const ArmCoordCalib_t* calib) {
    if (arm >= (uint8_t)ARM_COUNT || calib == NULL) {
        return 0U;
    }
    /* s 只能取 ±1：s=0 会让逆变换除零 */
    if ((calib->x_sign != 1 && calib->x_sign != -1) ||
        (calib->y_sign != 1 && calib->y_sign != -1)) {
        return 0U;
    }
    g_arm_calib[arm] = *calib;
    g_arm_calib_written[arm] = 1U;
    return 1U;
}

uint8_t Production_Motor_ArmCoordReady(void) {
    for (uint8_t a = 0U; a < (uint8_t)ARM_COUNT; a++) {
        if (g_arm_calib_written[a] == 0U) {
            return 0U;
        }
    }
    return 1U;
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
    taskEXIT_CRITICAL();
    /* Direction writes acquire the I2C3 mutex and need unmasked HAL/pulse ticks. */
    st = StartRelativeMoveInternal(axis, distance_mm, 1U, search_rpm);
    /* A reference event can now be committed while I2C is in progress.
     * Never leave a just-started search running after that event already closed it. */
    if (xy_ref_ctx[axis].committed) {
        Axis_EmergencyStop((Axis_ID_t)axis);
        axis_position[axis] = xy_ref_ctx[axis].expected_ref_mm;
        target_position[axis] = axis_position[axis];
        pending_move[axis] = 0.0f;
        taskENTER_CRITICAL();
        motor_done_flags |= (1U << axis);
        taskEXIT_CRITICAL();
        return MOTOR_OK;
    }
    if (st != MOTOR_OK && st != MOTOR_BUSY) {
        xy_ref_ctx[axis].active = 0U;
        xy_ref_ctx[axis].committed = 0U;
        xy_ref_ctx[axis].state = XY_REF_SEARCH_FAULT;
    }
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
Motor_Status_t Production_Motor_StartZUpperReferenceSearch(uint8_t arm,
                                                          float correction_budget_mm) {
    Motor_Status_t st;
    float distance_mm;
    MotorAxis_t z_axis;
    Axis_ID_t z_id;
    ZRefSearchContext_t* ctx;

    if (correction_budget_mm <= 0.0f) {
        return MOTOR_INVALID_PARAM;
    }

    arm = ArmSanitize(arm);
    z_axis = ZMotorAxis(arm);
    z_id = ZAxisId(arm);
    ctx = &z_ref_ctx[arm];

    if (Axis_GetState(z_id) == MOTOR_STATE_RUNNING) {
        return MOTOR_BUSY;
    }

    if (!Production_Motor_IsVerticalReady(z_axis)) {
        return MOTOR_NOT_ENABLED;
    }

    /* 回上参考点的口径按方案固定为：
     * - 先按当前账本朝 Z_REFERENCE_UPPER_MM 走主运动；
     * - 若主运动没命中，再向上做有限补找；
     * - 命中后以参考点为单一真值重锚定。 */
    ResetZReferenceContext(arm);
    ctx->active = 1U;
    ctx->committed = 0U;
    ctx->state = Z_REF_SEARCH_MAIN_MOVE;
    ctx->target = Z_REF_TARGET_UPPER;
    ctx->target_ref_mm = Z_REFERENCE_UPPER_MM;
    ctx->correction_budget_mm = correction_budget_mm;
    ClearAxisResumeState(z_axis);
    taskENTER_CRITICAL();
    motor_done_flags &= ~ZDoneMask(arm);
    taskEXIT_CRITICAL();

    distance_mm = Z_REFERENCE_UPPER_MM - axis_position[z_axis];
    ZRefDebugLogStart(arm,
                      "upper",
                      axis_position[z_axis],
                      Z_REFERENCE_UPPER_MM,
                      distance_mm,
                      correction_budget_mm,
                      0.0f,
                      0U);
    /* 账本显示“已经在零点”并不代表参考链可省略。
     * 此时仍要走一段很短的向上补找，靠实体参考点确认真值，而不是盲信软件坐标。 */
    if (fabsf(distance_mm) < 0.01f) {
        ctx->correction_start_tick = osKernelGetTickCount();
        ArmZSpeedOverride(arm, Z_CORRECTION_SPEED_RPM);
        st = Production_Motor_MoveRelative(z_axis, -correction_budget_mm);
        if (st == MOTOR_OK) {
            ctx->state = Z_REF_SEARCH_CORRECTION;
            return MOTOR_OK;
        }
        ctx->active = 0U;
        ctx->state = Z_REF_SEARCH_FAULT;
        return st;
    }

    /* 回零主运动段钉住原速度，不跟随生产全速翻倍 */
    ArmZSpeedOverride(arm, Z_HOME_MAIN_MOVE_RPM);
    st = Production_Motor_MoveRelative(z_axis, distance_mm);
    if (st != MOTOR_OK) {
        if (st != MOTOR_BUSY) {
            ctx->active = 0U;
            ctx->state = Z_REF_SEARCH_FAULT;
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
static Motor_Status_t StartZUpperReferenceCreepSearchInternal(uint8_t arm,
                                                            float max_travel_mm,
                                                            uint16_t creep_rpm,
                                                            uint8_t homing) {
    Motor_Status_t st;
    float current_z = 0.0f;
    MotorAxis_t z_axis;
    Axis_ID_t z_id;
    ZRefSearchContext_t* ctx;

    if (max_travel_mm <= 0.0f || creep_rpm == 0U) {
        return MOTOR_INVALID_PARAM;
    }

    arm = ArmSanitize(arm);
    z_axis = ZMotorAxis(arm);
    z_id = ZAxisId(arm);
    ctx = &z_ref_ctx[arm];
    if (homing && !SortingStateMachine_CanStartHomingAxis(z_axis)) return MOTOR_NOT_ENABLED;

    if (Axis_GetState(z_id) == MOTOR_STATE_RUNNING) {
        return MOTOR_BUSY;
    }

    if (!Production_Motor_IsVerticalReady(z_axis)) {
        return MOTOR_NOT_ENABLED;
    }

    /* 每次启动新的上参考 creep 搜索前，先把上一轮上下文完全清掉。
     * 这样即便本轮因“起点已在上参考点”而短路完成，也不会继承上一轮的 FAULT/DONE 残留状态。 */
    ResetZReferenceContext(arm);
    Production_Motor_GetPosition(z_axis, &current_z);
    if (Production_Motor_IsZUpperReferenceStable(arm)) {
        if (homing && !SortingStateMachine_CanStartHomingAxis(z_axis)) return MOTOR_NOT_ENABLED;
        if (fabsf(current_z - Z_REFERENCE_UPPER_MM) <= Z_HOME_NEAR_ZERO_TOLERANCE_MM) {
            return Production_Motor_FinalizeZReferencePosition(arm, Z_REFERENCE_UPPER_MM);
        }
        RecordZReferenceFault(arm, Z_REF_FAULT_UPPER_ACTIVE_OUT_OF_TOL);
        return MOTOR_INVALID_PARAM;
    }
    if (homing && !SortingStateMachine_CanStartHomingAxis(z_axis)) return MOTOR_NOT_ENABLED;

    ctx->active = 1U;
    ctx->committed = 0U;
    ctx->state = Z_REF_SEARCH_MAIN_MOVE;
    ctx->target = Z_REF_TARGET_UPPER;
    ctx->target_ref_mm = Z_REFERENCE_UPPER_MM;
    ctx->correction_budget_mm = 0.0f;
    ClearAxisResumeState(z_axis);
    taskENTER_CRITICAL();
    motor_done_flags &= ~ZDoneMask(arm);
    taskEXIT_CRITICAL();

    ZRefDebugLogStart(arm,
                      "upper-creep",
                      current_z,
                      Z_REFERENCE_UPPER_MM,
                      -max_travel_mm,
                      0.0f,
                      0.0f,
                      0U);

    if (homing) {
        st = Production_Motor_MoveRelativeWithSpeed(z_axis, -max_travel_mm, creep_rpm);
    } else {
        ArmZSpeedOverride(arm, creep_rpm);
        st = Production_Motor_MoveRelative(z_axis, -max_travel_mm);
    }
    if (st != MOTOR_OK) {
        if (st != MOTOR_BUSY) {
            ctx->active = 0U;
            ctx->state = Z_REF_SEARCH_FAULT;
        }
        return st;
    }

    return MOTOR_OK;
}

Motor_Status_t Production_Motor_StartZUpperReferenceCreepSearch(uint8_t arm,
                                                              float max_travel_mm,
                                                              uint16_t creep_rpm) {
    return StartZUpperReferenceCreepSearchInternal(arm, max_travel_mm, creep_rpm, 0U);
}

Motor_Status_t Production_Motor_MoveZToUpperReferenceHoming(uint8_t arm) {
    return StartZUpperReferenceCreepSearchInternal(arm,
        Z_UPPER_REF_FORMAL_CREEP_MAX_TRAVEL_MM, Z_UPPER_REF_CREEP_RPM, 1U);
}

/**
  * @brief  启动 Z 轴下参考搜索
  * @note   和回上参考最大的区别是：起步前必须确认“已经真正离开上参考”。
  *         否则如果上参考输入还维持高电平，主运动刚起步那一下就会把旧电平误当成新命中，
  *         现场表现会很像“还没真往下走就自己认到点了”。
  */
Motor_Status_t Production_Motor_StartZLowerReferenceSearch(uint8_t arm,
                                                          float target_mm,
                                                          float correction_budget_mm,
                                                          float upper_release_window_mm) {
    Motor_Status_t st;
    float distance_mm;
    MotorAxis_t z_axis;
    Axis_ID_t z_id;
    ZRefSearchContext_t* ctx;

    if (correction_budget_mm <= 0.0f || upper_release_window_mm <= 0.0f) {
        return MOTOR_INVALID_PARAM;
    }

    arm = ArmSanitize(arm);
    z_axis = ZMotorAxis(arm);
    z_id = ZAxisId(arm);
    ctx = &z_ref_ctx[arm];

    if (Axis_GetState(z_id) == MOTOR_STATE_RUNNING) {
        return MOTOR_BUSY;
    }

    if (!Production_Motor_IsVerticalReady(z_axis)) {
        return MOTOR_NOT_ENABLED;
    }

    /* 去下参考点比回上点多一个“先离开上点”的约束：
     * 如果起步时上参考仍为高电平，必须先确认已经真正离开上点，
     * 否则会把起步阶段的静态高电平误当成新的参考命中。 */
    ResetZReferenceContext(arm);
    ctx->active = 1U;
    ctx->committed = 0U;
    ctx->target = Z_REF_TARGET_LOWER;
    ctx->target_ref_mm = target_mm;
    ctx->correction_budget_mm = correction_budget_mm;
    ctx->release_window_pulses = Distance_mm_To_Pulses(upper_release_window_mm,
                                                       z_id,
                                                       MOTOR_DIR_CW);
    if (ZIsUpperActive(arm)) {
        ctx->state = Z_REF_SEARCH_LEAVING_UPPER;
    } else {
        ctx->state = Z_REF_SEARCH_MAIN_MOVE;
    }
    ClearAxisResumeState(z_axis);
    taskENTER_CRITICAL();
    motor_done_flags &= ~ZDoneMask(arm);
    taskEXIT_CRITICAL();

    distance_mm = target_mm - axis_position[z_axis];
    ZRefDebugLogStart(arm,
                      "lower",
                      axis_position[z_axis],
                      target_mm,
                      distance_mm,
                      correction_budget_mm,
                      upper_release_window_mm,
                      ctx->release_window_pulses);
    /* 与回上点相同，即便账本看起来已经在目标高度，也仍要走“有限补找确认”。
     * 下参考点是物理真值，不允许只靠旧软件位置短路完成。 */
    if (fabsf(distance_mm) < 0.01f) {
        ctx->correction_start_tick = osKernelGetTickCount();
        ArmZSpeedOverride(arm, Z_CORRECTION_SPEED_RPM);
        st = Production_Motor_MoveRelative(z_axis, correction_budget_mm);
        if (st == MOTOR_OK) {
            ctx->state = Z_REF_SEARCH_CORRECTION;
            return MOTOR_OK;
        }
        ctx->active = 0U;
        ctx->state = Z_REF_SEARCH_FAULT;
        return st;
    }

    /* 回零主运动段钉住原速度，不跟随生产全速翻倍 */
    ArmZSpeedOverride(arm, Z_HOME_MAIN_MOVE_RPM);
    st = Production_Motor_MoveRelative(z_axis, distance_mm);
    if (st != MOTOR_OK) {
        if (st != MOTOR_BUSY) {
            ctx->active = 0U;
            ctx->state = Z_REF_SEARCH_FAULT;
        }
        return st;
    }

    return MOTOR_OK;
}

Motor_Status_t Production_Motor_MoveZToUpperReference(uint8_t arm) {
    float current_z = 0.0f;
    MotorAxis_t z_axis = ZMotorAxis(arm);

    arm = ArmSanitize(arm);
    Production_Motor_GetPosition(z_axis, &current_z);
    if (Production_Motor_IsZUpperReferenceStable(arm)) {
        if (fabsf(current_z - Z_REFERENCE_UPPER_MM) <= Z_HOME_NEAR_ZERO_TOLERANCE_MM) {
            return Production_Motor_FinalizeZReferencePosition(arm, Z_REFERENCE_UPPER_MM);
        }
        RecordZReferenceFault(arm, Z_REF_FAULT_UPPER_ACTIVE_OUT_OF_TOL);
        return MOTOR_INVALID_PARAM;
    }

    return Production_Motor_StartZUpperReferenceSearch(arm, Z_CORRECTION_BUDGET_UP_MM);
}

Motor_Status_t Production_Motor_MoveZToUpperReferenceFormalCreep(uint8_t arm) {
    return Production_Motor_StartZUpperReferenceCreepSearch(arm,
                                                            Z_UPPER_REF_FORMAL_CREEP_MAX_TRAVEL_MM,
                                                            Z_UPPER_REF_CREEP_RPM);
}

Motor_Status_t Production_Motor_MoveZToUpperReferenceAfterFoamPickup(uint8_t arm) {
    return Production_Motor_StartZUpperReferenceCreepSearch(arm,
                                                            Z_UPPER_REF_FORMAL_CREEP_MAX_TRAVEL_MM,
                                                            Z_GETFOAM_PICKUP_UPPER_REF_CREEP_RPM);
}

Motor_Status_t Production_Motor_MoveZToLowerReference(uint8_t arm) {
    return Production_Motor_StartZLowerReferenceSearch(arm,
                                                       Z_REFERENCE_LOWER_MM,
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
ZReferenceProgress_t Production_Motor_ProcessZReferenceSearch(uint8_t arm) {
    Motor_Status_t st;
    TickType_t now_tick;
    MotorAxis_t z_axis;
    Axis_ID_t z_id;
    ZRefSearchContext_t* ctx;
    uint8_t homing;

    arm = ArmSanitize(arm);
    z_axis = ZMotorAxis(arm);
    z_id = ZAxisId(arm);
    ctx = &z_ref_ctx[arm];
    homing = (g_state_machine[arm].sys_state == SYS_STATE_HOMING) ? 1U : 0U;

    if (!ctx->active) {
        if (ctx->state == Z_REF_SEARCH_DONE) {
            return Z_REF_PROGRESS_DONE;
        }
        if (ctx->state == Z_REF_SEARCH_FAULT) {
            return Z_REF_PROGRESS_FAULT;
        }
        return Z_REF_PROGRESS_IDLE;
    }

    now_tick = osKernelGetTickCount();

    /* 轮询兜底：PC8/XL9555 中断未上报时，直接使用已刷新缓存完成 Z 参考点收口。 */
    if (ctx->target == Z_REF_TARGET_UPPER &&
        ZIsUpperActive(arm)) {
        if (Production_Motor_CommitZReferenceHit(arm,
                                                 Z_REFERENCE_UPPER_MM,
                                                 Axis_GetCurrentPulses(z_id),
                                                 now_tick) == MOTOR_OK) {
            ZRefDebugLogState(arm, "poll upper hit");
            return Z_REF_PROGRESS_DONE;
        }
        RecordZReferenceFault(arm, Z_REF_FAULT_UNEXPECTED_UPPER_HIT);
        (void)Production_Motor_FaultZReferenceSearch(arm);
        return Z_REF_PROGRESS_FAULT;
    }

    if (ctx->target == Z_REF_TARGET_LOWER &&
        ctx->state != Z_REF_SEARCH_LEAVING_UPPER &&
        ZIsLowerActive(arm)) {
        if (Production_Motor_CommitZReferenceHit(arm,
                                                 ctx->target_ref_mm,
                                                 Axis_GetCurrentPulses(z_id),
                                                 now_tick) == MOTOR_OK) {
            ZRefDebugLogState(arm, "poll lower hit");
            return Z_REF_PROGRESS_DONE;
        }
        RecordZReferenceFault(arm, Z_REF_FAULT_UNEXPECTED_LOWER_HIT);
        (void)Production_Motor_FaultZReferenceSearch(arm);
        return Z_REF_PROGRESS_FAULT;
    }

    if (ctx->state == Z_REF_SEARCH_LEAVING_UPPER) {
        /* 下行起步阶段，先等上参考稳定释放。
         * 如果走完释放窗口还没脱离上点，说明传感器或运动方向有问题，直接判故障。 */
        if (IsZUpperReferenceReleasedStable(arm)) {
            ZRefDebugLogState(arm, "upper released");
            ctx->state = Z_REF_SEARCH_MAIN_MOVE;
        } else if (Axis_GetCurrentPulses(z_id) >= ctx->release_window_pulses) {
            ZRefDebugLogState(arm, "release stuck");
            RecordZReferenceFault(arm, Z_REF_FAULT_RELEASE_STUCK);
            (void)Production_Motor_FaultZReferenceSearch(arm);
            return Z_REF_PROGRESS_FAULT;
        }
    }

    if (ctx->state == Z_REF_SEARCH_START_CORRECTION) {
        ZRefDebugLogState(arm, "start correction");
        ctx->correction_start_tick = osKernelGetTickCount();
        if (ctx->target == Z_REF_TARGET_UPPER) {
            /* 上参考无限搜索：一段主运动走空就按整窗口续爬下一段，
             * 直到该臂上限位触发命中；不再有窗口/补找/超时失败判定。
             * 传感器失效时本搜索不会自行收口，靠急停/复位中止。 */
            if (homing) {
                st = Production_Motor_MoveRelativeWithSpeed(z_axis,
                    -Z_UPPER_REF_FORMAL_CREEP_MAX_TRAVEL_MM, Z_UPPER_REF_CREEP_RPM);
            } else {
                ArmZSpeedOverride(arm, Z_UPPER_REF_CREEP_RPM);
                st = Production_Motor_MoveRelative(z_axis,
                    -Z_UPPER_REF_FORMAL_CREEP_MAX_TRAVEL_MM);
            }
            if (st == MOTOR_OK) {
                ctx->state = Z_REF_SEARCH_MAIN_MOVE;
                return Z_REF_PROGRESS_RUNNING;
            }
        } else {
            /* 下参考仍走低速有限补找：后续是否成功由参考事件或超时/走空判定收口 */
            ArmZSpeedOverride(arm, Z_CORRECTION_SPEED_RPM);
            st = Production_Motor_MoveRelative(z_axis,
                                               ctx->correction_budget_mm);
            if (st == MOTOR_OK) {
                ctx->state = Z_REF_SEARCH_CORRECTION;
                return Z_REF_PROGRESS_RUNNING;
            }
        }
        ctx->active = 0U;
        ctx->state = Z_REF_SEARCH_FAULT;
        return Z_REF_PROGRESS_FAULT;
    }

    if (ctx->state == Z_REF_SEARCH_CORRECTION &&
        Production_Motor_IsReached(z_axis)) {
        if (ctx->target != Z_REF_TARGET_LOWER) {
            RecordZReferenceFault(arm, Z_REF_FAULT_CORRECTION_MISS);
            (void)Production_Motor_FaultZReferenceSearch(arm);
            return Z_REF_PROGRESS_FAULT;
        }
        ctx->state = Z_REF_SEARCH_WAIT_TARGET_CONFIRM;
        ctx->post_reached_observe_start_tick = now_tick;
        ZRefDebugLogState(arm, "wait target confirm");
        return Z_REF_PROGRESS_RUNNING;
    }

    if (ctx->state == Z_REF_SEARCH_WAIT_TARGET_CONFIRM &&
        (now_tick - ctx->post_reached_observe_start_tick) >=
            (Z_REF_POST_REACHED_OBSERVE_MS)) {
        if (HasConflictingZReferenceLevel(arm)) {
            RecordZReferenceFault(arm, Z_REF_FAULT_BOTH_ACTIVE);
            (void)Production_Motor_FaultZReferenceSearch(arm);
            return Z_REF_PROGRESS_FAULT;
        }
        RecordZReferenceFault(arm, Z_REF_FAULT_CORRECTION_MISS);
        (void)Production_Motor_FaultZReferenceSearch(arm);
        return Z_REF_PROGRESS_FAULT;
    }

    if ((ctx->state == Z_REF_SEARCH_CORRECTION ||
         ctx->state == Z_REF_SEARCH_WAIT_TARGET_CONFIRM) &&
        (now_tick - ctx->correction_start_tick) > (Z_CORRECTION_TIMEOUT_MS)) {
        RecordZReferenceFault(arm, Z_REF_FAULT_CORRECTION_TIMEOUT);
        (void)Production_Motor_FaultZReferenceSearch(arm);
        return Z_REF_PROGRESS_FAULT;
    }

    if (ctx->state == Z_REF_SEARCH_DONE) {
        return Z_REF_PROGRESS_DONE;
    }
    if (ctx->state == Z_REF_SEARCH_FAULT) {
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
ZReferenceProgress_t Production_Motor_AdvanceZReferenceMove(uint8_t arm) {
    ZReferenceProgress_t z_progress;

    arm = ArmSanitize(arm);
    z_progress = Production_Motor_ProcessZReferenceSearch(arm);

    if (z_progress == Z_REF_PROGRESS_DONE) {
        return Z_REF_PROGRESS_DONE;
    }

    if (z_progress == Z_REF_PROGRESS_FAULT) {
        return Z_REF_PROGRESS_FAULT;
    }

    if (!Production_Motor_IsZReferenceActive(arm) &&
        Production_Motor_IsReached(ZMotorAxis(arm))) {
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
Motor_Status_t Production_Motor_CancelZReferenceSearch(uint8_t arm) {
    uint32_t current_pulses = 0U;
    uint32_t target_pulses = 0U;
    float completed_ratio;
    float completed_distance;
    MotorAxis_t z_axis;
    Axis_ID_t z_id;
    ZRefSearchContext_t* ctx;

    arm = ArmSanitize(arm);
    z_axis = ZMotorAxis(arm);
    z_id = ZAxisId(arm);
    ctx = &z_ref_ctx[arm];

    if (!ctx->active) {
        return MOTOR_OK;
    }

    /* Z参考搜索取消后的冻结原则与 XY 一致：
     * 保住当前已走进度，清空补找上下文，但不把当前位置强行“修正成参考真值”。 */
    if (Axis_FreezeProgress(z_id, &current_pulses, &target_pulses) != 0U) {
        if ((target_pulses > 0U) && (current_pulses > 1U)) {
            completed_ratio = (float)(current_pulses - 1U) / (float)target_pulses;
            completed_distance = pending_move[z_axis] * completed_ratio;
            axis_position[z_axis] += completed_distance;
        }
    }

    Axis_EmergencyStop(z_id);
    Production_Motor_FinishVertical(z_axis);
    pending_move[z_axis] = 0.0f;
    target_position[z_axis] = axis_position[z_axis];
    ClearAxisResumeState(z_axis);
    ctx->active = 0U;
    ctx->committed = 0U;
    ctx->state = Z_REF_SEARCH_ABORTED;
    taskENTER_CRITICAL();
    motor_done_flags |= ZDoneMask(arm);
    taskEXIT_CRITICAL();

    return MOTOR_OK;
}

/**
  * @brief  提交一次合法的 Z 参考命中
  * @note   一旦提交成功，这次搜索链就算“以参考真值收口完成”了：
  *         当前位置直接重锚定到 ref_mm，resume 语义被清掉，后续再来的同类电平
  *         要么被 ignore，要么会被当作异常触发处理。
  */
Motor_Status_t Production_Motor_CommitZReferenceHit(uint8_t arm,
                                                    float ref_mm,
                                                    uint32_t trigger_pulses,
                                                    uint32_t trigger_tick) {
    ZRefSearchContext_t* ctx;

    arm = ArmSanitize(arm);
    ctx = &z_ref_ctx[arm];

    ZRefDebugLogState(arm, "commit hit");
    if (ctx->committed) {
        return MOTOR_OK;
    }
    if (!ctx->active) {
        return MOTOR_INVALID_PARAM;
    }

    (void)Production_Motor_FinalizeZReferencePosition(arm, ref_mm);

    ctx->active = 0U;
    ctx->committed = 1U;
    ctx->state = Z_REF_SEARCH_DONE;
    ctx->trigger_pulses = trigger_pulses;
    ctx->trigger_tick = trigger_tick;
    taskENTER_CRITICAL();
    motor_done_flags |= ZDoneMask(arm);
    taskEXIT_CRITICAL();

    return MOTOR_OK;
}

/**
  * @brief  直接把当前 Z 位置收口为某个参考真值
  * @note   这是“命中已确认/人工确认已成立”后的最终落账入口。
  *         和 Cancel 最大的区别是：这里会明确把 axis_position/target_position
  *         都钉到 ref_mm，后续业务可以把它当成新真值继续用。
  */
Motor_Status_t Production_Motor_FinalizeZReferencePosition(uint8_t arm, float ref_mm) {
    MotorAxis_t z_axis;
    Axis_ID_t z_id;

    arm = ArmSanitize(arm);
    z_axis = ZMotorAxis(arm);
    z_id = ZAxisId(arm);

    Axis_EmergencyStop(z_id);
    Production_Motor_FinishVertical(z_axis);
    axis_position[z_axis] = ref_mm;
    pending_move[z_axis] = 0.0f;
    target_position[z_axis] = ref_mm;
    ClearAxisResumeState(z_axis);
    taskENTER_CRITICAL();
    motor_done_flags |= ZDoneMask(arm);
    taskEXIT_CRITICAL();
    ZRefDebugLogState(arm, "finalize");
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
Motor_Status_t Production_Motor_FaultZReferenceSearch(uint8_t arm) {
    MotorAxis_t z_axis;
    Axis_ID_t z_id;
    ZRefSearchContext_t* ctx;

    arm = ArmSanitize(arm);
    z_axis = ZMotorAxis(arm);
    z_id = ZAxisId(arm);
    ctx = &z_ref_ctx[arm];

    ZRefDebugLogState(arm, "fault");
    if (!ctx->active) {
        if (ctx->state == Z_REF_SEARCH_FAULT) {
            return MOTOR_OK;
        }
        return MOTOR_INVALID_PARAM;
    }

    Axis_EmergencyStop(z_id);
    Production_Motor_FinishVertical(z_axis);
    pending_move[z_axis] = 0.0f;
    target_position[z_axis] = axis_position[z_axis];
    ClearAxisResumeState(z_axis);

    ctx->active = 0U;
    ctx->committed = 0U;
    ctx->state = Z_REF_SEARCH_FAULT;
    taskENTER_CRITICAL();
    motor_done_flags |= ZDoneMask(arm);
    taskEXIT_CRITICAL();

    return MOTOR_OK;
}

uint8_t Production_Motor_IsZReferenceActive(uint8_t arm) {
    return z_ref_ctx[ArmSanitize(arm)].active;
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
ZReferenceEventResult_t Production_Motor_HandleZReferenceEvent(uint8_t arm,
                                                              uint16_t gpio_pin,
                                                              uint32_t trigger_pulses,
                                                              uint32_t trigger_tick) {
    ZRefSearchContext_t* ctx;

    arm = ArmSanitize(arm);
    ctx = &z_ref_ctx[arm];

    if (!ctx->active) {
        return Z_REF_EVENT_IGNORED;
    }

    if (gpio_pin == ZUpperPin(arm)) {
        if (ctx->target == Z_REF_TARGET_UPPER) {
            if (Production_Motor_CommitZReferenceHit(arm,
                                                     Z_REFERENCE_UPPER_MM,
                                                     trigger_pulses,
                                                     trigger_tick) == MOTOR_OK) {
                return Z_REF_EVENT_COMMITTED;
            }
            return Z_REF_EVENT_FAULT;
        }

        if (ctx->state == Z_REF_SEARCH_LEAVING_UPPER) {
            return Z_REF_EVENT_IGNORED;
        }

        RecordZReferenceFault(arm, Z_REF_FAULT_UNEXPECTED_UPPER_HIT);
        (void)Production_Motor_FaultZReferenceSearch(arm);
        return Z_REF_EVENT_FAULT;
    }

    if (gpio_pin == ZLowerPin(arm)) {
        if (ctx->target == Z_REF_TARGET_LOWER &&
            ctx->state != Z_REF_SEARCH_LEAVING_UPPER) {
            if (Production_Motor_CommitZReferenceHit(arm,
                                                     ctx->target_ref_mm,
                                                     trigger_pulses,
                                                     trigger_tick) == MOTOR_OK) {
                return Z_REF_EVENT_COMMITTED;
            }
        }

        RecordZReferenceFault(arm, Z_REF_FAULT_UNEXPECTED_LOWER_HIT);
        (void)Production_Motor_FaultZReferenceSearch(arm);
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
uint8_t Production_Motor_ShouldIgnoreZReferenceEvent(uint8_t arm, uint16_t gpio_pin) {
    ZRefSearchContext_t* ctx;
    float current_z;

    arm = ArmSanitize(arm);
    ctx = &z_ref_ctx[arm];
    current_z = axis_position[ZMotorAxis(arm)];

    if (ctx->state != Z_REF_SEARCH_DONE) {
        return 0U;
    }

    if (gpio_pin == ZUpperPin(arm) &&
        ctx->target == Z_REF_TARGET_UPPER &&
        fabsf(current_z - Z_REFERENCE_UPPER_MM) <= Z_HOME_NEAR_ZERO_TOLERANCE_MM) {
        return 1U;
    }

    if (gpio_pin == ZLowerPin(arm) &&
        ctx->target == Z_REF_TARGET_LOWER &&
        fabsf(current_z - ctx->target_ref_mm) <= Z_HOME_NEAR_ZERO_TOLERANCE_MM) {
        return 1U;
    }

    return 0U;
}

ZReferenceFaultReason_t Production_Motor_GetZReferenceFaultReason(uint8_t arm) {
    return z_ref_fault_reason[ArmSanitize(arm)];
}

void Production_Motor_SetZReferenceFaultReason(uint8_t arm, ZReferenceFaultReason_t reason) {
    z_ref_fault_reason[ArmSanitize(arm)] = reason;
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
        resume_prepare_timestamp[axis] = 0;
    }
    motor_done_flags = MOTOR_DONE_ALL6;
    resume_flags = 0;
    resume_prepare_flags = 0;
    taskEXIT_CRITICAL();

    for (uint8_t arm = 0U; arm < (uint8_t)ARM_COUNT; arm++) {
        Production_Motor_FinishVertical(ZMotorAxis(arm));
    }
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
    for (uint8_t arm = 0U; arm < (uint8_t)ARM_COUNT; arm++) {
        ResetZReferenceContext(arm);
    }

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

/** @brief XY限位失能锁存标志（按臂独立）：1=该臂被限位事件锁死，须上位机复位才解除 */
static uint8_t xy_limit_latched[ARM_COUNT] = {0U};
static uint8_t xy_safety_home_requested = 0U;

/**
  * @brief  XY 限位触发锁存：急停 + 失能该臂 XY，锁存报警现场
  * @param  arm: 机械臂编号 0=臂1 1=臂2
  * @note   由安全监控任务在非回零状态确认限位压住后调用；
  *         解除唯一入口是 Production_Motor_ClearXYLimitFault（上位机复位链）
  */
void Production_Motor_LatchXYLimitFault(uint8_t arm) {
    arm = ArmSanitize(arm);
    xy_limit_latched[arm] = 1U;
    Production_Motor_EmergencyStop();   /* 先停脉冲，再切失能 */
    Axis_Disable((Axis_ID_t)AxisOf(arm, MOTOR_AXIS_X1));
    Axis_Disable((Axis_ID_t)AxisOf(arm, MOTOR_AXIS_Y1));
}

#if DUAL_ARM_FIX_ENABLE
/* F6：复位只清本臂的限位锁存。数组本身是 [ARM_COUNT] 且查询带 arm，
 * 唯独清零接口遍历两臂——一臂复位会悄悄抹掉另一臂「撞过限位待确认」的证据。 */
void Production_Motor_ClearXYLimitFault(uint8_t arm) {
    xy_limit_latched[ArmSanitize(arm)] = 0U;
}
#else
void Production_Motor_ClearXYLimitFault(void) {
    for (uint8_t a = 0U; a < (uint8_t)ARM_COUNT; a++) {
        xy_limit_latched[a] = 0U;
    }
}
#endif

uint8_t Production_Motor_IsXYLimitLatched(uint8_t arm) {
    return xy_limit_latched[ArmSanitize(arm)];
}

uint8_t Production_Motor_IsZUpperLimitActive(uint8_t arm) {
    return ZIsUpperActive(arm);
}

#if DUAL_ARM_FIX_ENABLE
void Production_Motor_SetCoverLeapfrog(uint8_t arm, uint8_t active) {
    cover_leapfrog_active[ArmSanitize(arm)] = (active != 0U) ? 1U : 0U;
}

uint8_t Production_Motor_IsCoverLeapfrog(uint8_t arm) {
    return cover_leapfrog_active[ArmSanitize(arm)];
}
#else
void Production_Motor_SetCoverLeapfrog(uint8_t active) {
    cover_leapfrog_active = (active != 0U) ? 1U : 0U;
}

uint8_t Production_Motor_IsCoverLeapfrog(void) {
    return cover_leapfrog_active;
}
#endif

uint8_t Production_Motor_IsXYSafetyHomeRequested(void) {
    return xy_safety_home_requested;
}

void Production_Motor_ClearXYSafetyHomeRequest(void) {
    xy_safety_home_requested = 0U;
}

/**
  * @brief  XY 使能联动评估（由状态机任务每轮泵一次）
  * @param  arm: 机械臂编号 0=臂1 1=臂2
  * @param  xy_required: 1=当前状态需要XY参与（TRACK/MOVE），全程保持使能
  * @note   使能条件：本臂无锁存 且 (本臂 Z 上限位触发 或 xy_required)。
  *         失能切换只在 X/Y 都空闲时执行——运动中切 EN 会掉力，账本与实物错位。
  *         限位读数走 XL9555 缓存（低电平=触发）；读不到按未触发处理（失效安全）。
  */
void Production_Motor_UpdateXYEnable(uint8_t arm, uint8_t xy_required) {
    Axis_ID_t x_id;
    Axis_ID_t y_id;

    arm = ArmSanitize(arm);
    x_id = (Axis_ID_t)AxisOf(arm, MOTOR_AXIS_X1);
    y_id = (Axis_ID_t)AxisOf(arm, MOTOR_AXIS_Y1);

    if (xy_limit_latched[arm]) {
        Axis_Disable(x_id);
        Axis_Disable(y_id);
        return;
    }
    if (ZIsUpperActive(arm) || xy_required) {
        Axis_Enable(x_id);
        Axis_Enable(y_id);
        return;
    }
    if (Axis_GetState(x_id) != MOTOR_STATE_RUNNING &&
        Axis_GetState(y_id) != MOTOR_STATE_RUNNING) {
        Axis_Disable(x_id);
        Axis_Disable(y_id);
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
uint8_t Production_Motor_IsZUpperReferenceStable(uint8_t arm) {
    uint16_t bit = ZUpperBit(arm);

    if (!XL9555_ReadPin(bit)) {  /* 该臂 Z 上限位未激活 */
        return 0U;
    }

    osDelay(Z_REF_STABLE_CONFIRM_MS);
    return XL9555_ReadPin(bit) ? 1U : 0U;  /* 低电平触发 */
}

/* Private functions ---------------------------------------------------------*/

/* XY 参考搜索对 X/Y 轴成立（含两臂）；单独抽 helper 是为了把这种轴种类判断收口，
 * 避免上层到处手写 axis==X1 || axis==Y1。
 * 2026-11-08 四代机双臂：原实现只认 X1/Y1，导致臂2 的 XY 回零链全部被拒；
 * 现改为按轴类判定，X2/Y2 同样走同一套参考搜索上下文（xy_ref_ctx 本就按轴索引）。 */
static uint8_t IsXYReferenceAxis(MotorAxis_t axis) {
    return (MotorIsXAxis(axis) || MotorIsYAxis(axis)) ? 1U : 0U;
}

/* 只清某轴的普通 Resume 资格，不碰 axis_position/pending_move/target_position 这些位置真值。
 * 也就是说这不是“回滚该轴所有现场”，只是禁止它继续按旧剩余位移续跑。 */
static void ClearAxisResumeState(MotorAxis_t axis) {
    resume_flags &= ~(1U << axis);
    resume_prepare_flags &= ~(1U << axis);
    resume_prepare_timestamp[axis] = 0;
}

static void ResetZReferenceContext(uint8_t arm) {
    ZRefSearchContext_t* ctx;

    arm = ArmSanitize(arm);
    ctx = &z_ref_ctx[arm];

    /* 每次开始新的 Z 参考链前都要把上下文完全清干净：
     * 旧的触发脉冲、超时起点、速度覆盖、故障原因都不能串到下一轮。 */
    ctx->active = 0U;
    ctx->committed = 0U;
    ctx->state = Z_REF_SEARCH_IDLE;
    ctx->target = Z_REF_TARGET_NONE;
    ctx->target_ref_mm = 0.0f;
    ctx->correction_budget_mm = 0.0f;
    ctx->release_window_pulses = 0U;
    ctx->correction_start_tick = 0U;
    ctx->post_reached_observe_start_tick = 0U;
    ctx->trigger_pulses = 0U;
    ctx->trigger_tick = 0U;
    z_speed_override_active[arm] = 0U;
    z_speed_override_rpm[arm] = 0U;
    z_ref_fault_reason[arm] = Z_REF_FAULT_NONE;
    /* Z 参考搜索链全程用原始加减速，清掉生产态残留的 boost 标志 */
    Axis_SetRampBoost(ZAxisId(arm), 0U);
}

static void ArmZSpeedOverride(uint8_t arm, uint16_t rpm) {
    arm = ArmSanitize(arm);
    z_speed_override_active[arm] = 1U;
    z_speed_override_rpm[arm] = rpm;
}

/**
 * @brief 对外导出：预置下一次 Z 轴 MoveRelative 的临时速度
 * @note 一次性生效，被下一次 Z 轴运动消费后自动恢复 MOTOR_RPM_Z。
 */
void Production_Motor_ArmZSpeedOverride(uint8_t arm, uint16_t rpm) {
    ArmZSpeedOverride(arm, rpm);
}

/**
  * @brief  对外导出：Z 轴"强覆盖"速度（**优先生效**，不会被按距分档覆盖）
  * @note   与 Production_Motor_ArmZSpeedOverride 的区别：后者在非参考搜索态下会被
  *         SelectMoveSpeedPolicy 按距分档覆盖（实为死档）；本接口在策略函数内部优先返回。
  *         一次性使用：调用方在下发完这次运动后必须调用 ClearZSpeedEx()。
  * @param  arm: 机械臂编号 0=臂1 1=臂2
  * @param  rpm: 目标转速
  */
void Production_Motor_ArmZSpeedEx(uint8_t arm, uint16_t rpm) {
    arm = ArmSanitize(arm);
    z_speed_ex_active[arm] = 1U;
    z_speed_ex_rpm[arm] = rpm;
}

/** @brief 清除指定臂 Z 轴"强覆盖"速度（恢复按距分档） */
void Production_Motor_ClearZSpeedEx(uint8_t arm) {
    arm = ArmSanitize(arm);
    z_speed_ex_active[arm] = 0U;
    z_speed_ex_rpm[arm] = 0U;
}

static void RecordZReferenceFault(uint8_t arm, ZReferenceFaultReason_t reason) {
    z_ref_fault_reason[ArmSanitize(arm)] = reason;
}

static void ZRefDebugLogStart(uint8_t arm,
                              const char* action,
                              float current_z,
                              float target_mm,
                              float distance_mm,
                              float correction_budget_mm,
                              float release_window_mm,
                              uint32_t release_window_pulses) {
    char buf[192];

    arm = ArmSanitize(arm);
    snprintf(buf,
             sizeof(buf),
             "[Z REF DBG][A%u] %s start pos=%.3f target=%.3f dist=%.3f corr=%.3f rel=%.3fmm(%lu) upper=%u lower=%u\r\n",
             (unsigned int)(arm + 1U),
             action,
             current_z,
             target_mm,
             distance_mm,
             correction_budget_mm,
             release_window_mm,
             (unsigned long)release_window_pulses,
             (unsigned int)ZIsUpperActive(arm),
             (unsigned int)ZIsLowerActive(arm));
    Shell_Print(buf);
}

static void ZRefDebugLogState(uint8_t arm, const char* tag) {
    char buf[224];
    ZRefSearchContext_t* ctx;

    arm = ArmSanitize(arm);
    ctx = &z_ref_ctx[arm];

    snprintf(buf,
             sizeof(buf),
             "[Z REF DBG][A%u] %s state=%s target=%s pos=%.3f cur_pulses=%lu rel_limit=%lu upper=%u lower=%u fault=%u\r\n",
             (unsigned int)(arm + 1U),
             tag,
             ZRefStateName(ctx->state),
             ZRefTargetName(ctx->target),
             axis_position[ZMotorAxis(arm)],
             (unsigned long)Axis_GetCurrentPulses(ZAxisId(arm)),
             (unsigned long)ctx->release_window_pulses,
             (unsigned int)ZIsUpperActive(arm),
             (unsigned int)ZIsLowerActive(arm),
             (unsigned int)z_ref_fault_reason[arm]);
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

static uint8_t IsZUpperReferenceReleasedStable(uint8_t arm) {
    uint16_t bit = ZUpperBit(arm);

    if (XL9555_ReadPin(bit)) {  /* 该臂 Z 上限位已激活 */
        return 0U;
    }

    osDelay(Z_REF_RELEASE_DEBOUNCE_MS);
    return !XL9555_ReadPin(bit) ? 1U : 0U;  /* 确认已释放 */
}

static uint8_t HasConflictingZReferenceLevel(uint8_t arm) {
    ZRefSearchContext_t* ctx = &z_ref_ctx[ArmSanitize(arm)];

    if (ctx->target == Z_REF_TARGET_LOWER) {
        return ZIsUpperActive(arm) ? 1U : 0U;  /* 回下时上限位不应激活 */
    }

    if (ctx->target == Z_REF_TARGET_UPPER) {
        return ZIsLowerActive(arm) ? 1U : 0U;  /* 回上时下限位不应激活 */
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
    if (MotorIsZAxis(motor_axis)) {
        uint8_t z_arm = (motor_axis >= MOTOR_AXIS_X2) ? 1U : 0U;
        ZRefSearchContext_t* ctx = &z_ref_ctx[z_arm];

        if (ctx->active &&
            (ctx->state == Z_REF_SEARCH_MAIN_MOVE ||
             ctx->state == Z_REF_SEARCH_LEAVING_UPPER)) {
            /* Z主运动完成不等于参考收口完成。
             * 中断回调这里只负责把流程推进到“准备补找”，最终是否成功仍由任务上下文判定。
             * 上参考搜索不设失败上限：一段走空只切状态，由任务上下文续爬下一段 */
            ctx->state = Z_REF_SEARCH_START_CORRECTION;
            return;
        }
    }

    /* 设置完成标志 */
    UBaseType_t uxSavedInterruptStatus = taskENTER_CRITICAL_FROM_ISR();
    motor_done_flags |= (1 << motor_axis);
    taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);

    /* 仅Z轴运动完成后需要禁用（有刹车） */
    if (MotorIsZAxis(motor_axis)) {
        Production_Motor_FinishVertical(motor_axis);
    }
}
