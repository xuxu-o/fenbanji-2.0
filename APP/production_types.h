/**
  ******************************************************************************
  * @file           : production_types.h
  * @brief          : 分拣系统 - 核心数据结构定义（精简版）
  ******************************************************************************
  * @attention
  *
  * 本文件定义了XYZ三轴分拣系统的核心数据结构，包括：
  * - 电机轴定义
  * - 系统标志位
  * - 电机完成标志掩码
  *
  * 注意：状态机、队列、区域管理等结构待后续讨论后新增
  *
  ******************************************************************************
  */

#ifndef __PRODUCTION_TYPES_H__
#define __PRODUCTION_TYPES_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "usart.h"  /* 引入UART_HandleTypeDef */

/* Exported types ------------------------------------------------------------*/

/**
  * @brief  电机轴枚举（必须严格对齐 motor.h 的 Axis_ID_t，见该处说明）
  * @note   四代机双臂六轴；臂1 三值保持 0/1/2 与三代机完全一致。
  */
typedef enum {
    MOTOR_AXIS_X1 = 0,  /**< 臂1 X - 垂直传送带方向（左+右-） */
    MOTOR_AXIS_Y1,      /**< 臂1 Y - **沿传送带方向**：样品沿 **+Y** 移动
                        *   （初始 y = −DEFAULT_CAMERA_OFFSET_MM，进入 y=0，走向 y=675 出口） */
    MOTOR_AXIS_Z1,      /**< 臂1 Z - 垂直升降（有刹车） */
    MOTOR_AXIS_X2,      /**< 臂2 X */
    MOTOR_AXIS_Y2,      /**< 臂2 Y */
    MOTOR_AXIS_Z2,      /**< 臂2 Z */
    MOTOR_AXIS_MAX      /**< 轴数量 = 6（同时作“无单轴归属”哨兵） */
} MotorAxis_t;

/* ============================================================================
 * 轴映射辅助（四代机双臂）
 * ============================================================================ */

/**
 * @brief  机械臂数量（四代机双臂）
 * @note   统一在此定义：production_motor.c 需要按 arm 建数组，而
 *         sorting_state_machine.h 也用它声明 g_state_machine[]；
 *         放本文件可避免两头文件互相 include。
 */
#ifndef ARM_COUNT
#define ARM_COUNT   2U
#endif

/**
  * @brief  跨臂遗留问题修复总闸（实施清单第 8 节 F1~F6）
  * @note   0 = 全部修复代码不参与编译，编译产物与修复前逐字节一致；
  *         1 = 启用按臂停止 / 带速同步 / 意图快照 / 蛙跳按臂 / 灯蜂鸣聚合 / 限位按臂清。
  *         独立于 ARM_COORD_ENABLE(P2) 与 INTER_ARM_ADMIT_ENABLE(P4)：本批修的是
  *         「默认配置下本来就在跑」的既有行为，不依赖现场标定，可最先开闸验收。
 *         放本文件是因为 production_motor.h / sorting_state_machine.h 都包含它。
 *
 *         【2026-11-20 23:16 开闸：0U → 1U，用户拍板】
 *         开闸后同时生效的既有行为变化（全部是修 bug，不依赖 A1/A2 标定）：
 *           1) 停止/急停/中止改为按臂（Production_Motor_StopArm），另一臂不再被连带停；
 *           2) 0x40 带速改由 TIM4 全局写一次、两臂挂 pending 同步；
 *           3) 意图快照 + 蛙跳判定按臂，避免两臂互相污染；
 *           4) 三色灯/蜂鸣改为全局聚合写一次（arm1 不再覆盖 arm0）；
 *           5) 限位清故障按臂；
 *           6) 0x62 取消抓取按 1B 区号生效（上位机须发 1~5 区号，发 0B 会回 0x06）。
 *         本闸与 ARM_COORD_ENABLE / INTER_ARM_ADMIT_ENABLE 相互独立。
 *         ⚠️ 状态更新：**ARM_COORD_ENABLE 已于 2026-11-22 13:25 由 0 改为 1（闸②开启，用户拍板）**；
 *            INTER_ARM_ADMIT_ENABLE 仍为 0U（闸③未开，两臂互锁尚未生效）。
 */
#define DUAL_ARM_FIX_ENABLE  1U

/**
 * @brief  本地轴 -> 全局轴：arm 0 用 X1/Y1/Z1，arm 1 用 X2/Y2/Z2
 * @note   依赖 MotorAxis_t / Axis_ID_t 严格同序（S3 已保证：X1=0,Y1,Z1,X2,Y2,Z2）。
 *         local_axis 传 MOTOR_AXIS_X1/Y1/Z1，arm 传 0/1。
 */
#define AxisOf(arm, local_axis)  ((MotorAxis_t)((uint8_t)(local_axis) + (uint8_t)(arm) * 3U))

/** @brief MotorAxis_t 版轴类判断（APP 层用；motor.c 内部另有一套 Axis_ID_t 版） */
#define MotorIsXAxis(a)  ((a) == MOTOR_AXIS_X1 || (a) == MOTOR_AXIS_X2)
#define MotorIsYAxis(a)  ((a) == MOTOR_AXIS_Y1 || (a) == MOTOR_AXIS_Y2)
#define MotorIsZAxis(a)  ((a) == MOTOR_AXIS_Z1 || (a) == MOTOR_AXIS_Z2)

/**
  * @brief  系统标志位结构体
  * @note   使用位域节省内存
  */
typedef struct {
    uint8_t emergency_stop : 1;  /**< 急停标志 - 1=急停触发 */
    uint8_t pause : 1;           /**< 暂停标志 - 1=暂停请求 */
    uint8_t running : 1;         /**< 运行标志 - 1=系统运行中 */
    uint8_t need_homing : 1;     /**< 回原点标志 - 1=需要执行回原点 */
    uint8_t fault : 1;           /**< 故障标志 - 1=系统故障 */
    uint8_t reserved : 3;        /**< 保留位 */
} SystemFlags_t;

/**
  * @brief  电机完成标志位掩码
  */
#define MOTOR_DONE_X    (1 << 0)  /**< 臂1 X轴完成标志 */
#define MOTOR_DONE_Y    (1 << 1)  /**< 臂1 Y轴完成标志 */
#define MOTOR_DONE_Z    (1 << 2)  /**< 臂1 Z轴完成标志 */
#define MOTOR_DONE_X2   (1 << 3)  /**< 臂2 X轴完成标志 */
#define MOTOR_DONE_Y2   (1 << 4)  /**< 臂2 Y轴完成标志 */
#define MOTOR_DONE_Z2   (1 << 5)  /**< 臂2 Z轴完成标志 */
/* 下列两个保留三代机语义（只覆盖臂1），当前工程未引用：
 * 状态机已改用 sm.c 的 SM_DONE_XY(sm)/SM_DONE_Z(sm) 按 arm_id 移位取掩码。 */
#define MOTOR_DONE_XYZ  (MOTOR_DONE_X | MOTOR_DONE_Y | MOTOR_DONE_Z)  /**< 臂1 三轴全部完成 */
#define MOTOR_DONE_XY   (MOTOR_DONE_X | MOTOR_DONE_Y)  /**< 臂1 X/Y轴完成 */
#define MOTOR_DONE_ALL6 (0x3FU)  /**< 六轴全部完成（上电初始化用） */

/* ============================================================================
 * 分拣系统状态机定义
 * ============================================================================ */

/**
  * @brief  工作状态枚举（分拣流程）
  */
typedef enum {
    WORK_STATE_IDLE = 0,      /**< 空闲 - 等待样品数据 */
    WORK_STATE_TRACK,         /**< 追踪 - 计算并移动到拦截位置 */
    WORK_STATE_PICKUP,        /**< 吸附 - Z轴下降，电磁阀吸附 */
    WORK_STATE_MOVE,          /**< 移动 - 移动到目标区域 */
    WORK_STATE_PLACE,         /**< 放置 - Z轴下降，释放样品 */
    WORK_STATE_GETFOAM,       /**< 取膜 - 移动到海绵膜区，吸附 */
    WORK_STATE_COVER,         /**< 覆盖 - 回到样品位置，覆盖海绵膜 */
    WORK_STATE_PREMEASURE,    /**< 预测距 - 拦截前移动到摆放点并缓存下降距离 */
    WORK_STATE_MAX
} WorkState_t;

/**
  * @brief  系统状态枚举（全局控制）
  */
typedef enum {
    SYS_STATE_STANDBY = 0,    /**< 待机 - 等待开始命令 */
    SYS_STATE_RUNNING,        /**< 运行 - 正常工作 */
    SYS_STATE_PAUSE,          /**< 暂停 - 满框/传感器触发 */
    SYS_STATE_HOMING,         /**< 回零 - 电机归零中 */
    SYS_STATE_ERROR,          /**< 故障 - 等待复位 */
    SYS_STATE_ESTOP,          /**< 急停 - 紧急停止 */
    SYS_STATE_MAX
} SystemState_t;

/* ============================================================================
 * 样品数据结构定义
 * ============================================================================ */

/**
  * @brief  样品状态枚举
  */
typedef enum {
    SAMPLE_STATUS_PENDING = 0,    /**< 待处理 */
    SAMPLE_STATUS_PROCESSING,     /**< 处理中 */
    SAMPLE_STATUS_COMPLETED,      /**< 已完成 */
    SAMPLE_STATUS_DISCARDED       /**< 已舍弃（超出范围） */
} SampleStatus_t;

/**
  * @brief  样品数据结构
  */
typedef struct {
    uint8_t  zone_id;             /**< 区域ID (上位机发送，1~6，一个ID对应一个固定区域) */
    uint8_t  orientation_flag;    /**< 0=横板(默认)，1=竖板：PICKUP 前置低 PF12、取起后恢复高（2026-09-30） */
    float    camera_x;            /**< 视觉X坐标 (mm, 已换算到机台系: 见 VISION_X_ORIGIN_OFFSET_MM) */
    int16_t  initial_y;           /**< 初始Y坐标 = -(DEFAULT_CAMERA_OFFSET_MM)，Y-侧入口（相机检测点） */
    uint32_t timestamp_ms;        /**< 收到数据包的时间戳 (ms) */
    float    current_y_mm;        /**< 当前实时Y坐标（增量推进） */
    uint32_t last_update_tick_ms; /**< 上次推进到的tick时间 */
    uint16_t sequence_number;     /**< 样品序列号（全局递增，用于唯一标识） */
    uint8_t  status;              /**< 样品状态 (SampleStatus_t) */
} SampleData_t;

/* ============================================================================
 * 样品队列定义
 * ============================================================================ */

/**
  * @brief  样品队列大小
  */
#define SAMPLE_QUEUE_SIZE   24

/**
  * @brief  样品队列结构（FIFO）
  */
typedef struct {
    SampleData_t items[SAMPLE_QUEUE_SIZE];  /**< 样品数组 */
    uint8_t head;                           /**< 队首索引 */
    uint8_t tail;                           /**< 队尾索引 */
    uint8_t count;                          /**< 当前元素数量 */
} SampleQueue_t;

/* ============================================================================
 * 区域配置定义
 * ============================================================================ */

/**
  * @brief  区域数量定义
  */
#define ZONE_SAMPLE_COUNT   5   /**< 样品区域数量（2026-11-16 区域规划：5 物料区） */
#define ZONE_FOAM_COUNT     1   /**< 每臂珍珠棉区域数量（每臂唯一棉区 ID=6，ID7 空洞、ID8 预留） */
#define ZONE_TOTAL_COUNT    8   /**< 总区域数量（编号空间与侧链 motor_id 1~8 兼容；保留 ID7/ID8） */

/**
  * @brief  区域ID定义（机台系固定坐标见 zone_manager.c 区域表）
  * @note   2026-11-16 区域规划：区1~5 物料、区6 泡沫棉、区7 空洞、区8 预留；臂2 X 取负镜像。
  *         🔴 2026-11-21 坐标重排（580/880 两列，区1/区2、区3/区5 的 Y 对调），以 zone_manager.c 为准。
  *         🔴 2026-11-22 整体外移 320（580/880 → 900/1200）：原值实为闸②关闭时的账本读数，
  *            而 b_x=±320 按视觉口径反求，两者差 320；外移后换算账本恢复 580/880。Y 未动。
  */
#define ZONE_ID_SAMPLE_1    1   /**< 样品区域1 (900, 800) */
#define ZONE_ID_SAMPLE_2    2   /**< 样品区域2 (900, 0) */
#define ZONE_ID_SAMPLE_3    3   /**< 样品区域3 (1200, 800) */
#define ZONE_ID_SAMPLE_4    4   /**< 样品区域4 (1200, 400) */
#define ZONE_ID_SAMPLE_5    5   /**< 样品区域5 (1200, 0) */
#define ZONE_ID_FOAM_A      6   /**< 珍珠棉区域（唯一，900, 400） */
#define ZONE_ID_FOAM_B      8   /**< 预留：ID8 未使用（编号空间兼容保留；ID7 空洞） */

/**
  * @brief  区域配置结构
  */
typedef struct {
    float    center_x;            /**< 区域中心X坐标 (mm，机台系，支持小数) */
    float    center_y;            /**< 区域中心Y坐标 (mm，机台系，支持小数) */
    int16_t  current_height;      /**< 当前堆叠高度 (预留) */
    uint8_t  foam_zone_id;        /**< 对应海绵膜区域ID (6) */
} ZoneConfig_t;

/* ============================================================================
 * 拦截计划定义
 * ============================================================================ */

/**
  * @brief  拦截计划结构
  */
typedef struct {
    int16_t  intercept_x;         /**< 拦截点X坐标 (mm) */
    int16_t  intercept_y;         /**< 拦截点Y坐标 (mm) */
    uint32_t eta_ms;              /**< 样品到达拦截点的剩余时间 (ms) */
    uint8_t  reachable;           /**< 是否可达 (1=可达, 0=不可达) */
} InterceptPlan_t;

/* ============================================================================
 * 系统配置参数定义
 * ============================================================================ */

/**
  * @brief  分拣区域边界常量（传送带方向 Y-→Y+，样品从Y=0进入、Y=950离开）
  */
#define SORTING_AREA_Y_MAX      950.0f   /**< 分拣区域Y轴出口边界（样品离开，Y+方向末端）。
                                          *   🔴 2026-11-21 现场改值 700 → 950（用户指令）：抓取窗口后延 250mm，
                                          *      拦截点最远可到 Y=950，料超过 950 才判出区/丢料失败。
                                          *   连带影响：① 料在系统内停留 (O+950)/25 ≈ 58.3s（O=508；原 57.4s@484）；
                                          *   ② 队列峰值占用约 +21%（SAMPLE_QUEUE_SIZE=24，按实际节拍复核）；
                                          *   ③ 「丢料失败」上报时刻相应延后约 10s。
                                          *   ⚠️ 前提：传送带物理能到 Y=950 且无滚筒/挡板干涉；Y 软限位 ±2000 不拦。
                                          *   ⚠️ 与 MAX_POSITION_Y_MM 取交集得 planning_y_max（ic.c:396），改大须同时确认机械行程。 */
#define SORTING_AREA_Y_MIN      0.0f     /**< 分拣区域Y轴入口边界（样品进入，Y-方向起点） */
/* X 方向规划帽：与 motor.h 的 MIN/MAX_POSITION_X_MM 取交集后 = 有效的 PICKUP 拦截 X 范围
 * （intercept_calculator.c 的 planning_x_min/max）。
 * 2026-09-30 按现场要求由 ±2000 放宽到 **±4000**；
 * ⚠️ 必须与 motor.h 的 MIN/MAX_POSITION_X_MM 同改，否则实际范围仍被较严的那一个夹住。 */
#define SORTING_AREA_X_MAX      4000.0f   /**< X方向规划上限，实际限制由电机行程负责 */
#define SORTING_AREA_X_MIN      (-4000.0f)/**< X方向规划下限，实际限制由电机行程负责 */

/**
  * @brief  速度范围限制
  */
#define MIN_CONVEYOR_SPEED          1.0f      /**< 传送带速度最小值 (mm/s)  0.06m/Min*/
#define MAX_CONVEYOR_SPEED          500.0f    /**< 传送带速度最大值 (mm/s) */

/**
  * @brief  默认配置参数
  */
/* 摄像头到分拣区域入口的默认偏移量 (mm)：决定样品登记时的初始 Y = -该值。
 * ⚠️ 该值必须等于"相机检测线 → 分拣区入口(y=0)"的真实距离，量错方向会反：
 *    偏小 → 软件以为样品更靠前 → ETA 偏短 → 下压抓早；偏大 → 反之抓晚。
 * 换算关系（1:1）：**下压时刻的落点误差 = O_代码 − O_真实**，
 *    即 O 每 +Δmm，吸盘落点就沿带子 +Y 平移 Δmm（且不会移动拦截点 Y_int）。
 * 历史：2026-09-28 现场反馈"结构变更后抓早约 300mm" → 试调 700 → 当天改回 **500**。
 * 🔴 **2026-10-01 现场实测（决定性）**：
 *    ① `O=500` → 偏早 **50mm**（吸盘落在物体前方）
 *    ② `O=550` → 偏**晚 100mm**
 *    ③ `O=590` → 偏**晚 145mm**  ← 550→590 只加了 40，偏差就多了约 45mm
 *    ⇒ **斜率实测 ≈ 1.125，与"1:1"一致** ⇒ 这条关系成立，且**O 不是那个 ~14cm 的根源**。
 *    ⇒ ④ 试过 `O=460`（按直线外推的"零误差"值）后，现场要求**定在 500**。
 *      ⚠️ 按 ①②③ 拟合的直线，`O=500` 对应带子方向**偏晚约 45mm** ——
 *        现场若实测不是这个量级，说明那 ~14cm 的来源（最可能带速口径）另有其事，需重新拟合。
 *    ⚠️ 🔴 **2026-11-22 口径记录**：现场卷尺实测"相机线 → 分拣区入口"物理距离 = **508mm**。
 *       后续曾将本值设为 508，再恢复为 484；2026-11-24 调为 **500mm 抓取补偿值**，与物理距离相差 8mm。
 *       500 是抓取时序补偿值，不代表相机到入口的物理距离。
 *    ⚠️ 参数与固件真正需要的量仍差一个 Δ =（相机曝光 → 固件打时间戳）× 带速：
 *       Intercept_CreateSampleData() 的时间戳取**固件解析完串口那一刻**（调用处 osKernelGetTickCount()），
 *       并非相机曝光时刻。25mm/s 下 Δ 估计约 1~3mm；20mm/s 下相应更小，尚未单独扣除。
 *    ⚠️ 当前软件默认带速 20mm/s：O 等价于"相机→入口的走时"(O/V)，带速一变本值对应时长也变化。
 *    ⚠️ 判定用测量（20 秒可做完）：**带子走 1 米掐表** —— 20mm/s 应 **50.0 秒**。
 *       现有两条历史记录**互相矛盾、尚未终结**：本文件旧记"实测 ≈32 秒（比指令快 25%）"（50mm/s 时代）；
 *       Core/Src/main.c 上电带速注释记"指令 1.5m/min 实测 1.43m/min（慢 4.67%）"（10-12 标定后）。
 *       二者不可能同时成立 ⇒ **改本值后必须重掐一次 1 米/40 秒**，否则 508 换出的 ETA 仍会偏。
 *       辅助判据：**放料位置 Y 方向若准**（区域是绝对坐标）⇒ 机械臂 Y 标定没问题，误差确实在追踪的 O/V 这一路。
 * 🔴 2026-10-12 现场：抓取**偏晚约 15mm** ⇒ 当时按"O 偏大 → 抓晚、1:1"**减小 O**：499 → **484**（−15）。
 *    ⚠️ 该动作现定性为**补偿**，不是测量。当时回到物理真值 508 = **主动放弃那 15mm 补偿**：
 *       若 484 状态下落点是准的 ⇒ 改 508 后应按"偏晚约 +24mm（=508−484）"预期复测。
 * 🔴 2026-11-22 历程：484 → 500（+16）→ 508（物理实测值）→ **484（恢复补偿值）**。
 *    �
 
 
 +
 ��比 508，恢复 484 预期使抓取提前约 24mm。
 * 🔴 2026-11-24：补偿值 **484 → 494 → 500 → 514 → 519**；2026-11-26改为 **509（当前）**。
 * 上机复核办法：点动 Y 让吸盘中心对到相机检测线，读机台 Y 应 = **-508**；
 *  11	    或秒表法 O = 皮带真实速度 × (相机触发 → 样品到达 y=0 的耗时)。 */
#define DEFAULT_CAMERA_OFFSET_MM    504.0f    /**< 抓取时序补偿值 (mm)，物理距离实测为 508mm */
#define DEFAULT_CONVEYOR_SPEED      28.0f     /**< 传送带速度默认值 (mm/s)，即 **1.68 m/min**
                                                *   ⚠️ 这是**追踪账本（拦截计算）的速度来源**（g_conveyor_speed 初值，只有 0x40 才能改它）：
                                                *      不发 0x40 时它就是唯一口径，必须与 Core/Src/main.c 的上电默认寄存器
                                                *      （PSC=2/ARR=46090，脉冲比例校准后）以及真实物理带速三者一致，否则抓取偏差 ∝ 速度比。 */
#define DEFAULT_GRIPPER_SPEED_X     333.0f   /**< 机械手X轴默认速度 (mm/s) */
#define DEFAULT_GRIPPER_SPEED_Y     666.0f   /**< 机械手Y轴默认速度 (mm/s，按 X(333) 的 2 倍命令值设定，经 2:1 减速比后物理线速度与 X 持平 */
#define DEFAULT_GRIPPER_SPEED_XY    DEFAULT_GRIPPER_SPEED_Y  /**< 兼容旧单值接口，默认取较慢的Y轴速度 */
#define DEFAULT_GRIPPER_SPEED_Z     67.0f    /**< 机械手Z轴速度默认值 (mm/s) */

#define PICKUP_FIXED_DESCENT_MM     50.0f    /**< 拦截规划估算Z下压时间所用的固定距离(mm)；实际抓取下降距离仍按本臂测距换算 */
/* Z轴下降时间不再手工配置：由 Intercept_GetZDescentTimeMs() 按电机真实参数（RPM/加减速）自动估算 */

/**
  * @brief  系统配置参数结构（可运行时调整）
  */
typedef struct {
    float camera_offset_mm;       /**< 摄像头到分拣区域入口的距离 (mm) */
    float conveyor_speed;         /**< 传送带速度 (mm/s) */
    float gripper_speed_x;        /**< 机械手X轴速度 (mm/s) */
    float gripper_speed_y;        /**< 机械手Y轴速度 (mm/s) */
    float gripper_speed_z;        /**< 机械手Z轴速度 (mm/s) */
    uint16_t z_descent_time_ms;   /**< Z轴下降时间 (ms) */
} SystemConfig_t;

/* ============================================================================
 * 错误码定义
 * ============================================================================ */

/**
  * @brief  错误级别枚举
  */
typedef enum {
    ERROR_LEVEL_NONE = 0,         /**< 无错误 */
    ERROR_LEVEL_WARNING,          /**< 警告 - 可忽略，继续运行 */
    ERROR_LEVEL_RECOVERABLE,      /**< 可恢复 - 自动恢复后继续 */
    ERROR_LEVEL_FATAL             /**< 致命 - 需要人工干预 */
} ErrorLevel_t;

/**
  * @brief  错误码枚举
  */
typedef enum {
    ERROR_NONE = 0x00,            /**< 无错误 */
    /* 0x01-0x03 已删除 - 电机故障由驱动器自行处理 */
    ERROR_QUEUE_FULL = 0x10,      /**< 样品队列已满 */
    ERROR_QUEUE_EMPTY = 0x11,     /**< 样品队列为空 */
    ERROR_ZONE_FULL = 0x20,       /**< 区域已满框 */
    ERROR_ZONE_INVALID = 0x21,    /**< 无效区域ID */
    ERROR_SAMPLE_LOST = 0x30,     /**< 样品丢失（超出范围） */
    ERROR_INTERCEPT_FAIL = 0x31,  /**< 拦截失败 */
    ERROR_VACUUM_FAIL = 0x40,     /**< 真空吸附失败 */
    ERROR_POSITION_INVALID = 0x50,/**< 位置数据无效 */
    ERROR_COMM_TIMEOUT = 0x60,    /**< 通信超时 */
    ERROR_CRC_FAIL = 0x61,        /**< CRC校验失败 */
    ERROR_RIVAL_READY_TIMEOUT = 0x62, /**< 等待下层READY_TO_RUN超时 */
    ERROR_DIR_WRITE_FAIL = 0x70,    /**< 方向信号(DIR)写入 XL9555 失败（致命，需人工复位） */
    ERROR_STACK_OVERFLOW = 0x71,    /**< 已检测到任务栈边界破坏，重启后运动锁定 */
    ERROR_MSP_STACK = 0x72,         /**< MSP中断栈边界或栈底标记异常 */
    ERROR_CPU_FAULT = 0x73,         /**< CPU异常，重启后保持运动锁定 */
} ErrorCode_t;

#ifdef __cplusplus
}
#endif

#endif /* __PRODUCTION_TYPES_H__ */
