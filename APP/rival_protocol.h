/**
  ******************************************************************************
  * @file           : rival_protocol.h
  * @brief          : 侧链通信协议（fenjian2 ↔ fenjian2_rival）
  ******************************************************************************
  * @attention
  *
  * 本模块实现 fenjian2 与 fenjian2_rival 之间的侧链协议：
  * - 协议格式：AA 55 CMD LEN_L LEN_H DATA CRC_L CRC_H
  * - 0x76命令（下行）：电机移动指令（motor_id + distance_mm）
  * - 0x77命令（上行）：传感器触发上报（motor_id）
  * - CRC算法：CRC-16/MODBUS（多项式0xA001，初值0xFFFF）
  *
 * 应用场景：
 * - 样品放置后、珍珠棉取走后、珍珠棉覆盖后，通知下位机执行对应区域补偿
 * - 下位机光电传感器检测到样品移除后，触发上位机回零流程
  *
  * 协议格式：
  * 帧头(2) | 命令码(1) | 数据长度(2,小端) | 数据(N) | CRC(2,小端)
  * AA 55   | CMD       | LEN_L LEN_H      | DATA    | CRC_L CRC_H
  *
  ******************************************************************************
  */
/* 这是“主控 fenjian2 下位机 ↔ 第二下位机/步进板”的侧链协议。
 * 业务上主要承接两件事：
 * 1. 在样品/珍珠棉相关流程节点，通知第二下位机做对应区域补偿
 * 2. 第二下位机检测到区域满框/样品被取走后，反向触发主控暂停回零
 *
 * 说明：
 * - 当前物理 UART 承载口由 APP/mydefine.h 中的 RIVAL_LINK_UART 决定
 * - 当前默认是 UART4；PG14 已改作真空继电器输出，切回 USART6 前需重新分配 TX 引脚
 * - 本协议自身不关心具体走哪一路 UART，只关心帧格式与命令语义 */

#ifndef __RIVAL_PROTOCOL_H__
#define __RIVAL_PROTOCOL_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include "usart.h"

/* Exported constants --------------------------------------------------------*/

/**
  * @brief  协议常量定义
  */
#define RIVAL_FRAME_HEADER_1    0xAA    /**< 帧头字节1 */
#define RIVAL_FRAME_HEADER_2    0x55    /**< 帧头字节2 */
#define RIVAL_MAX_DATA_LEN      16      /**< 最大数据长度（限制数据包大小） */

/**
  * @brief  命令码定义
  * @note   与 production_uart 的命令码完全是两套命名空间，别混着看。
  */
#define RIVAL_CMD_MOTOR_MOVE        0x76    /**< 电机移动指令（下行：上位机→下位机） */
#define RIVAL_CMD_SENSOR_TRIGGER    0x77    /**< 传感器触发上报（上行：下位机→上位机） */
#define RIVAL_CMD_HOMING_COMPLETE   0x78    /**< 回零完成确认（下行：上位机→下位机） */
#define RIVAL_CMD_CLEAR_ALARM       0x79    /**< 清除报警（下行：fenjian2→fenjian2_rival） */
#define RIVAL_CMD_DEFERRED_STATE    0x7A    /**< 延迟回零状态上报（上行：fenjian2_rival→fenjian2） */
#define RIVAL_CMD_ABORT_DEFERRED    0x7B    /**< 放弃当前样品区延迟回零批次（下行：fenjian2→fenjian2_rival） */
#define RIVAL_CMD_MANUAL_ZONE_ADJUST 0x7C   /**< 区域升降手动校准（下行：fenjian2→fenjian2_rival） */

#define RIVAL_MANUAL_ZONE_DIR_UP     0x01U  /**< 物理上升 */
#define RIVAL_MANUAL_ZONE_DIR_DOWN   0x02U  /**< 物理下降 */
#define RIVAL_DEFERRED_PHASE_HAS_SAMPLE  0x01U  /**< 本批含样品区延迟回零 */
#define RIVAL_DEFERRED_PHASE_READY_TO_RUN 0x02U /**< 样品区已进入可运行窗口 */

/* Exported types ------------------------------------------------------------*/

/**
  * @brief  接收状态机枚举
  */
typedef enum {
    RIVAL_STATE_WAIT_HEADER1 = 0,    /**< 等待帧头1 (0xAA) */
    RIVAL_STATE_WAIT_HEADER2,        /**< 等待帧头2 (0x55) */
    RIVAL_STATE_WAIT_CMD,            /**< 等待命令码 */
    RIVAL_STATE_WAIT_LENGTH_L,       /**< 等待数据长度低字节 */
    RIVAL_STATE_WAIT_LENGTH_H,       /**< 等待数据长度高字节 */
    RIVAL_STATE_WAIT_DATA,           /**< 等待数据区 */
    RIVAL_STATE_WAIT_CRC_L,          /**< 等待CRC低字节 */
    RIVAL_STATE_WAIT_CRC_H           /**< 等待CRC高字节 */
} RivalRxState_t;

/**
  * @brief  数据帧结构体
  */
typedef struct {
    uint8_t header[2];                   /**< 帧头 AA 55 */
    uint8_t cmd;                         /**< 命令码 */
    uint16_t length;                     /**< 数据长度（小端序） */
    uint8_t data[RIVAL_MAX_DATA_LEN];    /**< 数据区 */
    uint16_t crc;                        /**< CRC校验（小端序） */
} RivalFrame_t;

/**
  * @brief  接收器结构体（状态机管理）
  */
typedef struct {
    RivalRxState_t state;                /**< 当前接收状态 */
    RivalFrame_t frame;                  /**< 当前帧缓冲 */
    uint8_t data_index;                  /**< 数据接收索引 */
} RivalReceiver_t;

/**
  * @brief  0x76 电机移动命令数据包（3字节）
  */
typedef struct {
    uint8_t motor_id;                    /**< 电机ID (1-8，对应样品区域1-6) */
    uint16_t distance_mm;                /**< 移动距离（mm，小端序） */
} __attribute__((packed)) RivalMotorMovePacket_t;

/**
  * @brief  0x77 传感器触发上报数据包（1字节）
  */
typedef struct {
    uint8_t motor_id;                    /**< 触发传感器的电机ID (1-8) */
} __attribute__((packed)) RivalSensorPacket_t;

/**
  * @brief  0x78 回零完成确认数据包（1字节）
  */
typedef struct {
    uint8_t motor_id;                    /**< 确认的电机ID (1-8，对应触发0x77的motor_id) */
} __attribute__((packed)) RivalHomingCompletePacket_t;

/**
  * @brief  0x7A 延迟回零状态上报数据包（2字节）
  */
typedef struct {
    uint8_t phase;                       /**< 状态阶段，见 RIVAL_DEFERRED_PHASE_* */
    uint8_t motor_id;                    /**< 当前批次代表 motor_id */
} __attribute__((packed)) RivalDeferredStatePacket_t;

/**
  * @brief  0x7C 区域升降手动校准数据包（6字节）
  */
typedef struct {
    uint8_t zone_id;                     /**< 区域ID (1-8) */
    uint8_t direction;                   /**< 方向（1=上升，2=下降） */
    float distance_mm;                   /**< 调整距离（mm，小端float） */
} __attribute__((packed)) RivalManualZoneAdjustPacket_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief  初始化接收器
  * @param  receiver: 接收器结构体指针
  * @retval 无
  */
void RivalProtocol_Init(RivalReceiver_t* receiver);

/**
  * @brief  发送0x76电机移动指令
  *
  * @param  huart: UART句柄（传入当前侧链物理口，通常为 RIVAL_LINK_UART）
  * @param  motor_id: 电机ID (1-8，当前业务通常直接传入zone_id)
  * @param  distance_mm: 移动距离（mm，按样品层/珍珠棉层两套业务口径传入）
  *
  * @retval HAL_StatusTypeDef: HAL_OK=成功，HAL_ERROR=失败
  *
  * @note   使用DMA非阻塞发送（uart_ring_write），与其他模块保持一致
  * @note   调用时机：State_Place / State_GetFoam / State_Cover 中对应补偿节点
  * @note   帧格式：AA 55 76 03 00 [motor_id] [distance_L] [distance_H] [CRC_L] [CRC_H]
  */
HAL_StatusTypeDef RivalProtocol_SendMoveCommand(
    UART_HandleTypeDef* huart,
    uint8_t motor_id,
    uint16_t distance_mm
);

/**
  * @brief  接收状态机（逐字节处理）
  *
  * @param  receiver: 接收器结构体指针
  * @param  byte: 接收到的字节
  *
  * @retval 1=完整帧接收完成且CRC校验通过，0=帧未完成或CRC错误
  *
  * @note   调用点：Task_UART_RX任务中，从uart_ring_getchar获取字节后调用
  * @note   [已废弃] 旧链路原本在收到完整0x77帧后调用 ZoneManager_HandleFullEvent()。
  *         四代机 ENABLE_RIVAL_LINK=0、USART3 已让给两个 Modbus 探头，侧链不再使用；
  *         当前满框由本臂 PLACE 复测堆高判定，只报警/上报并继续抓取。
  * @note   CRC校验失败时丢弃帧，不上报错误（自动恢复）
  */
uint8_t RivalProtocol_ReceiveByte(RivalReceiver_t* receiver, uint8_t byte);

/**
  * @brief  计算CRC-16/MODBUS校验码
  *
  * @param  data: 数据指针（帧头+命令+长度+数据区）
  * @param  length: 数据长度（不包括CRC本身）
  *
  * @retval uint16_t: CRC16值（小端序）
  *
  * @note   算法：CRC-16/MODBUS（多项式0xA001，初值0xFFFF）
  * @note   实现：查表法优化，移植自下位机代码
  */
uint16_t RivalProtocol_CalculateCRC(uint8_t* data, uint16_t length);

/**
  * @brief  发送0x78回零完成确认
  * @param  huart: UART句柄（传入当前侧链物理口，通常为 RIVAL_LINK_UART）
  * @param  motor_id: 电机ID (1-8，对应触发0x77的motor_id)
  * @retval HAL_StatusTypeDef
  * @note   使用DMA非阻塞发送（uart_ring_write）
  * @note   调用时机：传感器触发的回零完成后
  */
HAL_StatusTypeDef RivalProtocol_SendHomingComplete(
    UART_HandleTypeDef* huart,
    uint8_t motor_id
);

/**
  * @brief  发送0x79清除报警信号
  * @param  huart: UART句柄（传入当前侧链物理口，通常为 RIVAL_LINK_UART）
  * @retval HAL_StatusTypeDef
  * @note   使用DMA非阻塞发送（uart_ring_write）
  * @note   调用时机：收到上位机CMD_START_PRODUCTION后，通知fenjian2_rival清除报警
  */
HAL_StatusTypeDef RivalProtocol_SendClearAlarm(UART_HandleTypeDef* huart);
HAL_StatusTypeDef RivalProtocol_SendAbortDeferred(UART_HandleTypeDef* huart);

/**
  * @brief  发送0x7C区域升降手动校准命令
  * @param  huart: UART句柄（传入当前侧链物理口，通常为 RIVAL_LINK_UART）
  * @param  zone_id: 区域ID (1-8)
  * @param  direction: 方向（1=上升，2=下降）
  * @param  distance_mm: 调整距离（mm，float）
  * @retval HAL_StatusTypeDef
  * @note   首版沿用现有侧链轻量风格，只负责发送，不额外等待ACK
  */
HAL_StatusTypeDef RivalProtocol_SendManualZoneAdjust(
    UART_HandleTypeDef* huart,
    uint8_t zone_id,
    uint8_t direction,
    float distance_mm
);

#ifdef __cplusplus
}
#endif

#endif /* __RIVAL_PROTOCOL_H__ */
