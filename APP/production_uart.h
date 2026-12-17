/**
  ******************************************************************************
  * @file           : production_uart.h
  * @brief          : 分拣系统串口通信协议 — 适配 Python 上位机 V2
  ******************************************************************************
  * @attention
  *
  *  协议帧格式：
  *  AA 55 | ver(1) | addr(1) | seq(2) | cmd(1) | len(2) | payload(N) | CRC(2)
  *
  *  CRC 范围：从 ver 到 payload 结束（不含帧头 AA 55）
  *  CRC 算法：CRC-16/MODBUS（多项式 0xA001，初值 0xFFFF）
  *  应答规则：cmd_reply = cmd_request | 0x80，seq 原样带回
  *
  ******************************************************************************
  */

#ifndef __PRODUCTION_UART_H__
#define __PRODUCTION_UART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include "usart.h"

/* ============================================================================
 *  协议常量
 * ============================================================================ */

#define UART_FRAME_HEADER_1     0xAA
#define UART_FRAME_HEADER_2     0x55
#define PROTOCOL_VERSION        0x01
#define DEVICE_ADDRESS          0x01     /**< 本机 RS485 设备地址 (1~247) */
#define UART_MAX_DATA_LEN       128      /**< 最大 payload 长度 */

/* ============================================================================
 *  命令码 — 与 Python 上位机 CommandCode 完全对齐
 * ============================================================================ */

typedef enum {
    /* ---- 上位机 → 下位机 ---- */
    CMD_QUERY_IDENTITY      = 0x01,   /**< 查询身份（连接后第一条） */
    CMD_HEARTBEAT           = 0x02,   /**< 心跳（每秒一次） */
    CMD_HEARTBEAT_ALL       = 0x03,   /**< 整机心跳：一次返回两臂状态（应答0x83） */
    CMD_QUERY_FULL_STATUS   = 0x10,   /**< 查询完整状态 */
    CMD_START_PRODUCTION    = 0x20,   /**< 开始生产 */
    CMD_PAUSE_PRODUCTION    = 0x21,   /**< 暂停生产 */
    CMD_RESET_DEVICE        = 0x22,   /**< 复位设备 */
    CMD_EMERGENCY_STOP      = 0x23,   /**< 急停 */
    CMD_JOG_AXIS            = 0x30,   /**< 点动指定轴 */
    CMD_HOME_AXIS           = 0x31,   /**< 单轴回零 */
    CMD_HOME_ALL_AXES       = 0x32,   /**< 全轴回零 */
    CMD_STOP_ALL_AXES       = 0x33,   /**< 停止所有轴 */
    CMD_CONVEYOR_CONTROL    = 0x40,   /**< 传送带控制 */
    CMD_SET_DIGITAL_OUTPUT  = 0x50,   /**< 设置数字输出 */
    CMD_SEND_VISION_COORD   = 0x60,   /**< 发送视觉坐标 */
    CMD_SET_FOAM_STATUS     = 0x61,   /**< 设置五个区域珍珠棉状态（2026-11-16 由 6B 改 5B） */
    CMD_CANCEL_PICKUP       = 0x62,   /**< 按区取消抓取（1B payload=zone_id 1~5；2026-11-17 由 0B 改为按区；应答 0xE2） */
    CMD_QUERY_ENGINEERING_PARAMS = 0x63, /**< 工程参数读取：地址1、空payload，应答0xE3 */
    CMD_SET_ENGINEERING_PARAM    = 0x64, /**< 工程参数单项写入：地址1、id+int32微米，应答0xE4 */
    CMD_QUERY_AXIS_STATUS   = 0x71,   /**< 查询轴状态 */
    CMD_QUERY_IO            = 0x72,   /**< 查询 IO 状态 */
    CMD_QUERY_DIAG          = 0x73,   /**< 查询 RS485 链路诊断计数（仅调试，0x73） */
    CMD_QUERY_DIAG_TRACE    = 0x74,   /**< 分页读取 RAM 通讯事件记录（应答 0xF4） */
    CMD_QUERY_DIRECTION_DIAG = 0x75,  /**< 方向校验RAM快照，60字节，应答0xF5 */
    CMD_QUERY_STACK_DIAG     = 0x76,  /**< v2栈诊断：页0=116B，页1=112B，应答0xF6 */
    CMD_DIRECTION_TRACE     = 0x77,  /**< 控制方向异常/关联快照上报；主动帧0xF7 */

    /* ---- 下位机 → 上位机（主动上报） ---- */
    CMD_UNSOLICITED_STATUS  = 0xF0,   /**< 主动状态推送 */
    /* 事件型 ACK 的载体命令码：本身不是上位机下发的命令，
     * 由 Production_UART_SendACK() 取 CMD|0x80 = 0xFE 主动发出。
     * 帧格式仍是标准 2 字节 ACK，不新增帧类型；payload = [result_code, zone_id]。
     * 0x7E 在原命令表空闲，且 0xFE 不与帧头 AA55 冲突（本协议无字节转义）。 */
    CMD_EVENT_ZONE_FULL     = 0x7E,   /**< 区域满框/解除事件（响应码 0xFE） */
} UartCommand_t;

/* 工程维护参数：臂号编码在参数ID中，所有请求只发地址1，不广播。
 * 读取成功：[result=0, version=1, count=9] + 9 * [id(1), value_um(4 LE)]。
 * 写入请求：[id(1), absolute_value_um(4 LE)]，只修改该项。
 * 写入成功：[result=0, stage=2, id(1), actual_value_um(4 LE)]。
 * 任一请求失败：沿用2字节ACK [result, stage=2]。 */
#define ENGINEERING_PARAMS_VERSION       1U
#define ENGINEERING_PARAM_COUNT          9U
#define ENGINEERING_PARAM_ENTRY_LEN      5U
#define ENGINEERING_PARAMS_REPLY_LEN     (3U + ENGINEERING_PARAM_COUNT * ENGINEERING_PARAM_ENTRY_LEN)
#define ENGINEERING_PARAM_SET_REPLY_LEN  7U

typedef enum {
    ENGINEERING_PARAM_SENSOR_HEIGHT_ARM1 = 0x01, /**< 0~200mm */
    ENGINEERING_PARAM_SENSOR_HEIGHT_ARM2 = 0x02,
    ENGINEERING_PARAM_PICKUP_EXTRA_ARM1  = 0x03, /**< 0~50mm */
    ENGINEERING_PARAM_PICKUP_EXTRA_ARM2  = 0x04,
    ENGINEERING_PARAM_FOAM_EXTRA_ARM1    = 0x05, /**< 0~50mm */
    ENGINEERING_PARAM_FOAM_EXTRA_ARM2    = 0x06,
    ENGINEERING_PARAM_CAMERA_OFFSET     = 0x07, /**< 两臂共用，0~2000mm，仅整毫米 */
    ENGINEERING_PARAM_X_COMP_ARM1       = 0x08, /**< -200~+200mm */
    ENGINEERING_PARAM_X_COMP_ARM2       = 0x09
} EngineeringParamId_t;

/* ============================================================================
 *  设备状态码 — 与 Python DeviceState 完全对齐
 * ============================================================================ */

typedef enum {
    DEVICE_STATE_DISCONNECTED      = 0,
    DEVICE_STATE_INITIALIZING      = 1,
    DEVICE_STATE_NOT_HOMED         = 2,
    DEVICE_STATE_HOMING            = 3,
    DEVICE_STATE_STANDBY           = 4,
    DEVICE_STATE_RUNNING           = 5,
    DEVICE_STATE_PAUSED            = 6,
    DEVICE_STATE_ALARM             = 7,
    DEVICE_STATE_EMERGENCY_STOP    = 8,
    DEVICE_STATE_COMMUNICATION_LOST = 9
} DeviceStateCode_t;

/* ============================================================================
 *  帧结构 & 接收器
 * ============================================================================ */

/**
  * @brief  串口数据帧结构
  */
typedef struct {
    uint8_t  version;                  /**< 协议版本 (0x01) */
    uint8_t  address;                  /**< 设备地址 (1~247) */
    uint16_t sequence;                 /**< 指令序号 */
    uint8_t  cmd;                      /**< 命令码 */
    uint16_t payload_len;              /**< payload 长度 */
    uint8_t  payload[UART_MAX_DATA_LEN]; /**< payload 数据 */
    uint16_t crc;                      /**< CRC-16 */
} UartFrame_t;

/**
  * @brief  串口接收状态枚举
  */
typedef enum {
    UART_STATE_WAIT_HEADER1 = 0,
    UART_STATE_WAIT_HEADER2,
    UART_STATE_WAIT_VERSION,
    UART_STATE_WAIT_ADDRESS,
    UART_STATE_WAIT_SEQ_L,
    UART_STATE_WAIT_SEQ_H,
    UART_STATE_WAIT_CMD,
    UART_STATE_WAIT_LENGTH_L,
    UART_STATE_WAIT_LENGTH_H,
    UART_STATE_WAIT_DATA,
    UART_STATE_WAIT_CRC_L,
    UART_STATE_WAIT_CRC_H
} UartRxState_t;

/**
  * @brief  串口接收器结构体
  */
typedef struct {
    UartRxState_t state;
    UartFrame_t   frame;
    uint8_t       data_index;
} UartReceiver_t;

/* ============================================================================
 *  故障细分来源域（sorting_state_machine 内部使用）
 * ============================================================================ */

typedef enum {
    FAULT_DETAIL_DOMAIN_NONE = 0x00,
    FAULT_DETAIL_DOMAIN_XY_REF = 0x01,
    FAULT_DETAIL_DOMAIN_Z_REF = 0x02,
    FAULT_DETAIL_DOMAIN_GENERIC_POSITION = 0x03
} FaultDetailDomain_t;

/** 区域升降调整方向定义 */
#define ZONE_LIFT_DIR_UP      0x01U
#define ZONE_LIFT_DIR_DOWN    0x02U

/* ============================================================================
 *  ACK 结果码 & 执行阶段
 * ============================================================================ */

typedef enum {
    ACK_RESULT_ACCEPTED         = 0x00,
    ACK_RESULT_INVALID_STATE    = 0x01,
    ACK_RESULT_WORK_NOT_IDLE    = 0x02,
    ACK_RESULT_ADJUST_BUSY      = 0x03,
    ACK_RESULT_AXIS_NOT_READY   = 0x04,
    ACK_RESULT_OUT_OF_RANGE     = 0x05,
    ACK_RESULT_INVALID_PARAM    = 0x06,
    ACK_RESULT_BUSY_TRANSITION  = 0x07,
    ACK_RESULT_QUEUE_FULL       = 0x08,
    /* 事件型 ACK 专用：响应码 0xFE（= CMD_EVENT_ZONE_FULL|0x80）的 payload[0]。
     * 0x09 = 区域满框；0x00(ACCEPTED) = 该区域已解除满框。
     * 只对 0xFE 这一帧按事件码解释，其余命令的 ACK 语义不变。 */
    ACK_RESULT_ZONE_FULL        = 0x09
} AckResultCode_t;

typedef enum {
    ACK_STAGE_ACCEPTED  = 0,
    ACK_STAGE_EXECUTING = 1,
    ACK_STAGE_COMPLETED = 2
} AckStage_t;

/* ============================================================================
 *  Payload 结构体 — 与 Python pack_xxx 对齐
 * ============================================================================ */

/**
  * @brief  身份查询应答 payload (CMD_QUERY_IDENTITY | 0x80)
  * @note   [result_code=0] + "型号|MCU|序列号|固件版本" UTF-8
  */
#define IDENTITY_STRING "FUCUO_SORTER_CTRL|STM32H743ZGTx|SN001|V2.0.0"

/**
  * @brief  状态查询/心跳/主动上报 payload (0xF0)
  */
typedef struct {
    uint8_t  result_code;       /**< 0x00 = 正常 */
    uint8_t  state_code;        /**< DeviceStateCode_t */
    uint8_t  homed;             /**< 0=未回零, 1=已回零 */
    uint8_t  emergency;         /**< 0=正常, 1=急停中 */
    uint16_t alarm_code;        /**< 故障码 */
    uint32_t digital_inputs;    /**< 数字输入位图 (最多32路) */
    uint16_t digital_outputs;   /**< 数字输出位图 (最多16路) */
    int32_t  x_um;              /**< X轴位置 (μm) */
    int32_t  y_um;              /**< Y轴位置 (μm) */
    int32_t  z_um;              /**< Z轴位置 (μm) */
} __attribute__((packed)) FullStatusPayload_t;

/**
  * @brief  点动轴 payload (CMD_JOG_AXIS 0x30)
  */
typedef struct {
    uint8_t axis_id;            /**< 1=X, 2=Y, 3=Z */
    int8_t  direction;          /**< +1 或 -1 */
    int32_t step_um;            /**< 距离 (μm) */
    int32_t speed_um_s;         /**< 速度 (μm/s) */
} __attribute__((packed)) JogAxisPacket_t;

/**
  * @brief  传送带控制 payload (CMD_CONVEYOR_CONTROL 0x40)
  */
typedef struct {
    uint8_t direction_code;     /**< 0=停, 1=正转, 2=反转 */
    int32_t speed_um_s;         /**< 速度 (μm/s) */
} __attribute__((packed)) ConveyorControlPacket_t;

/**
  * @brief  视觉坐标 payload (CMD_SEND_VISION_COORD 0x60)
  * @note   共7字节：zone_id(1B) + camera_x(4B float, 小端序) + new_material_flag(1B) + orientation_flag(1B)
  *         动态区域规划已移除，上位机不再发送物料尺寸；
  *         一个 zone_id(1~5) 对应一个固定区域（2026-11-16 区域规划：5 物料区）
  *         2026-11-12 量纲闭环：视觉侧先把算法内部的归一化 [-1,1] 线性映射为
  *            [-600,600] mm（1:1，k=600）后发帧；本帧 camera_x 收到的仍是毫米，
 *            下位机不做归一化反变换，仍走 ic.c 的 机台X = 视觉X + VISION_X_ORIGIN_OFFSET_MM。
 *            🔴 2026-11-18 该偏移现场改 363.5 → 0、越界半宽 550 → 570（电气未接、A1/A2 未标定，先按新值走）；
 *               同日视觉X与机台X 改为同相，换算**去掉负号**（原 −视觉X → 视觉X）；
 *               视觉组 [-1,1]→[-600,600]mm 映射口径不变，电气接通后 A4/A5 一并实测重标。
 *         2026-09-30 新增 orientation_flag（旋转控制）：
 *           0 = 横板，1 = 竖板（PF12=转动控制引脚，默认低电平=断电=默认姿态）。
 *         🔴 2026-11-16 横竖板对调（下位机改法 2，本字段语义/发法不变）：
 *           0 = 横板 → 下位机在取出时转 H、抬起即回 L；1 = 竖板 → 全程不转；棉区横放。
 *           视觉侧照旧按板型发 0/1 即可，**不要**反过来发。
  *         ⚠️ 长度校验是严格的 `payload_len == sizeof()`，上位机必须同步改成 7 字节；
  *            仍发 6 字节会被直接判成 ACK_RESULT_INVALID_PARAM。
  */
typedef struct {
    uint8_t zone_id;            /**< 区域ID (1~5，一个ID对应一个固定区域) */
    float   camera_x;           /**< 视觉X坐标 (mm) */
    uint8_t new_material_flag;  /**< 1=LRU新物料替换，0=其他情况 */
    uint8_t orientation_flag;   /**< 0=横板(默认)，1=竖板（需 PF12 转动控制） */
} __attribute__((packed)) VisionCoordinatePacket_t;
/** Payload for CMD_SET_FOAM_STATUS (0x61): 共 5B，channel N*10 + state (0=skip foam, 1=need foam)，N=1~5。
 *  ⚠️ 2026-11-16 由 6B 改 5B（5 个物料区）；视觉组须同批改发 5B，否则被判 INVALID_PARAM。 */
typedef struct {
    uint8_t channel_status[5];
} __attribute__((packed)) FoamStatusPacket_t;


/**
  * @brief  样品分拣完成通知 (通过 0xF0 主动上报)
  * @note   旧协议 0xF1 已废弃，改用 0xF0 状态推送通知上位机
  */
typedef struct {
    uint8_t zone_id;
    uint8_t reason;             /**< 0=正常, 1=超时, 2=拦截失败 */
} __attribute__((packed)) SampleCompleteInfo_t;

/* ============================================================================
 *  API 函数
 * ============================================================================ */

/**
  * @brief  初始化串口接收器
  */
void Production_UART_Init(UartReceiver_t* receiver);

/**
  * @brief  串口接收处理（状态机）
  * @retval 1=完整帧且CRC通过, 0=未完成或错误
  */
uint8_t Production_UART_ReceiveByte(UartReceiver_t* receiver, uint8_t byte);

/**
  * @brief  CRC-16/MODBUS 计算
  */
uint16_t Production_UART_CalculateCRC(uint8_t* data, uint16_t length);

/**
  * @brief  通用发送帧
  * @param  address:  目标设备地址
  * @param  sequence: 指令序号
  * @param  cmd:      命令码
  */
HAL_StatusTypeDef Production_UART_SendFrame(
    UART_HandleTypeDef* huart,
    uint8_t  address,
    uint16_t sequence,
    uint8_t  cmd,
    const uint8_t* payload,
    uint16_t payload_len
);

/* Run only from UART_RX task, at most one nonblocking batch per 10ms. */
void Production_UART_ServiceDirectionTrace(UART_HandleTypeDef *huart);

/**
  * @brief  发送命令应答 (cmd = original_cmd | 0x80)
  * @param  original_cmd: 收到的命令码
  * @param  sequence:     收到的指令序号（原样带回）
  * @param  result_code:  ACK 结果码
  * @param  stage:        ACK 执行阶段
  */
HAL_StatusTypeDef Production_UART_SendACK(
    UART_HandleTypeDef* huart,
    uint8_t  address,
    uint8_t  original_cmd,
    uint16_t sequence,
    uint8_t  result_code,
    uint8_t  stage
);

HAL_StatusTypeDef Production_UART_SendDiagTrace(UART_HandleTypeDef *huart,
                                               uint8_t address,
                                               const UartFrame_t *request);

#define UART_HEARTBEAT_ALL_ARM_COUNT   2U
#define UART_HEARTBEAT_ALL_PAYLOAD_LEN 14U

/* Cached state snapshot; wire encoding is explicit and does not use struct layout. */
typedef struct {
    uint8_t address;
    uint8_t sys_state;
    uint8_t homed;
    uint16_t last_error;
} HeartbeatArmSnapshot_t;

HAL_StatusTypeDef Production_UART_SendHeartbeatAll(UART_HandleTypeDef *huart,
                                                  const UartFrame_t *request,
                                                  const HeartbeatArmSnapshot_t *arms,
                                                  uint8_t arm_count);

/**
  * @brief  发送设备状态 (用于 0xF0 主动上报)
  * @param  address: 本帧设备地址（四代机双臂：臂1=0x01、臂2=0x02）
  */
HAL_StatusTypeDef Production_UART_SendStatus(
    UART_HandleTypeDef* huart,
    uint8_t  address,
    uint8_t state_code,
    uint8_t homed,
    uint8_t emergency,
    uint16_t alarm_code
);

/**
  * @brief  将 SystemState_t 映射为 DeviceStateCode_t
  */
uint8_t Production_UART_MapSystemState(uint8_t sys_state);

/**
  * @brief  便捷函数：用状态机的 sys_state 发送状态上报
  * @param  address: 本帧设备地址（四代机双臂：臂1=0x01、臂2=0x02）
  */
HAL_StatusTypeDef Production_UART_SendSysState(
    UART_HandleTypeDef* huart,
    uint8_t  address,
    uint8_t sys_state,
    uint8_t homed,
    uint16_t alarm_code
);

#ifdef __cplusplus
}
#endif

#endif /* __PRODUCTION_UART_H__ */
