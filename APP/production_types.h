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
  * @brief  电机轴枚举（映射到motor.h的Axis_ID_t）
  * @note   XYZ三轴机械手位移控制
  */
typedef enum {
    MOTOR_AXIS_X = 0,  /**< X轴 - 垂直传送带方向（左+右-，行程±902.5mm） */
    MOTOR_AXIS_Y,      /**< Y轴 - 沿传送带方向（样品从+向-移动，行程±907.5mm） */
    MOTOR_AXIS_Z,      /**< Z轴 - 垂直升降（有刹车，行程0-450mm） */
    MOTOR_AXIS_MAX     /**< 轴数量 */
} MotorAxis_t;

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
#define MOTOR_DONE_X    (1 << 0)  /**< X轴完成标志 */
#define MOTOR_DONE_Y    (1 << 1)  /**< Y轴完成标志 */
#define MOTOR_DONE_Z    (1 << 2)  /**< Z轴完成标志 */
#define MOTOR_DONE_XYZ  (MOTOR_DONE_X | MOTOR_DONE_Y | MOTOR_DONE_Z)  /**< 三轴全部完成 */
#define MOTOR_DONE_XY   (MOTOR_DONE_X | MOTOR_DONE_Y)  /**< X/Y轴完成 */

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
    uint8_t  zone_id;             /**< 物料种类ID (上位机发送的zone_id) */
    float    camera_x;            /**< 视觉X坐标 (mm, 已换算到机台系: 机台X = -视觉X + 350) */
    float    length_x;            /**< 物料X方向尺寸 (mm) */
    float    width_y;             /**< 物料Y方向尺寸 (mm) */
    int16_t  initial_y;           /**< 初始Y坐标 = -(CAMERA_OFFSET_MM)，Y-侧入口（相机在分拣区Y=0前403mm） */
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
#define ZONE_SAMPLE_COUNT   6   /**< 样品区域数量 */
#define ZONE_FOAM_COUNT     2   /**< 海绵膜区域数量 */
#define ZONE_TOTAL_COUNT    8   /**< 总区域数量 */

/**
  * @brief  区域ID定义
  */
#define ZONE_ID_SAMPLE_1    1   /**< 样品区域1（左上） */
#define ZONE_ID_SAMPLE_2    2   /**< 样品区域2（左中） */
#define ZONE_ID_SAMPLE_3    3   /**< 样品区域3（左下） */
#define ZONE_ID_SAMPLE_4    4   /**< 样品区域4（右上） */
#define ZONE_ID_SAMPLE_5    5   /**< 样品区域5（右中） */
#define ZONE_ID_SAMPLE_6    6   /**< 样品区域6（右下） */
#define ZONE_ID_FOAM_A      7   /**< 海绵膜区域A（左侧） */
#define ZONE_ID_FOAM_B      8   /**< 海绵膜区域B（右侧） */

/**
  * @brief  区域配置结构
  */
typedef struct {
    int16_t  center_x;            /**< 区域中心X坐标 (mm) */
    int16_t  center_y;            /**< 区域中心Y坐标 (mm) */
    int16_t  current_height;      /**< 当前堆叠高度 (预留) */
    uint8_t  foam_zone_id;        /**< 对应海绵膜区域ID (7或8) */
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
  * @brief  分拣区域边界常量（传送带方向 Y-→Y+，样品从Y=0进入、Y=400离开）
  */
#define SORTING_AREA_Y_MAX      400.0f   /**< 分拣区域Y轴出口边界（样品离开，Y+方向末端） */
#define SORTING_AREA_Y_MIN      0.0f     /**< 分拣区域Y轴入口边界（样品进入，Y-方向起点） */
#define SORTING_AREA_X_MAX      350.0f    /**< 分拣区域X轴左边界 */
#define SORTING_AREA_X_MIN      (-350.0f) /**< 分拣区域X轴右边界 */

/**
  * @brief  速度范围限制
  */
#define MIN_CONVEYOR_SPEED          1.0f      /**< 传送带速度最小值 (mm/s)  0.06m/Min*/
#define MAX_CONVEYOR_SPEED          500.0f    /**< 传送带速度最大值 (mm/s) */

/**
  * @brief  默认配置参数
  */
#define DEFAULT_CAMERA_OFFSET_MM    403.0f    /**< 摄像头偏移量默认值 (mm) */
#define DEFAULT_CONVEYOR_SPEED      20.5f     /**< 传送带速度默认值 (mm/s) */
#define DEFAULT_GRIPPER_SPEED_X     333.0f   /**< 机械手X轴默认速度 (mm/s) */
#define DEFAULT_GRIPPER_SPEED_Y     666.0f   /**< 机械手Y轴默认速度 (mm/s，按 X(333) 的 2 倍命令值设定，经 2:1 减速比后物理线速度与 X 持平 */
#define DEFAULT_GRIPPER_SPEED_XY    DEFAULT_GRIPPER_SPEED_Y  /**< 兼容旧单值接口，默认取较慢的Y轴速度 */
#define DEFAULT_GRIPPER_SPEED_Z     67.0f    /**< 机械手Z轴速度默认值 (mm/s) */

#define PICKUP_FIXED_DESCENT_MM     20.0f    /**< PICKUP 固定下降距离 (mm)：回零后Z在上位，固定下降此距离到传送带取物料 */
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
} ErrorCode_t;

#ifdef __cplusplus
}
#endif

#endif /* __PRODUCTION_TYPES_H__ */
