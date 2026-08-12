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
    CMD_QUERY_AXIS_STATUS   = 0x71,   /**< 查询轴状态 */
    CMD_QUERY_IO            = 0x72,   /**< 查询 IO 状态 */

    /* ---- 下位机 → 上位机（主动上报） ---- */
    CMD_UNSOLICITED_STATUS  = 0xF0,   /**< 主动状态推送 */
} UartCommand_t;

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
    ACK_RESULT_QUEUE_FULL       = 0x08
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
  * @brief  视觉坐标 payload (CMD_SEND_VISION_COORDINATE 0x60)
  * @note   扩展为13字节：zone_id + camera_x + length_x + width_y
  *         length_x/width_y 用于动态区域规划
  */
typedef struct {
    uint8_t zone_id;            /**< 物料种类ID (上位机发送的zone_id) */
    float   camera_x;           /**< 视觉X坐标 (mm) */
    float   length_x;           /**< 物料X方向尺寸 (mm) */
    float   width_y;            /**< 物料Y方向尺寸 (mm) */
} __attribute__((packed)) VisionCoordinatePacket_t;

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

/**
  * @brief  发送命令应答 (cmd = original_cmd | 0x80)
  * @param  original_cmd: 收到的命令码
  * @param  sequence:     收到的指令序号（原样带回）
  * @param  result_code:  ACK 结果码
  * @param  stage:        ACK 执行阶段
  */
HAL_StatusTypeDef Production_UART_SendACK(
    UART_HandleTypeDef* huart,
    uint8_t  original_cmd,
    uint16_t sequence,
    uint8_t  result_code,
    uint8_t  stage
);

/**
  * @brief  发送设备状态 (用于 0xF0 主动上报)
  */
HAL_StatusTypeDef Production_UART_SendStatus(
    UART_HandleTypeDef* huart,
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
  */
HAL_StatusTypeDef Production_UART_SendSysState(
    UART_HandleTypeDef* huart,
    uint8_t sys_state,
    uint8_t homed,
    uint16_t alarm_code
);

#ifdef __cplusplus
}
#endif

#endif /* __PRODUCTION_UART_H__ */
