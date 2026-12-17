/**
  ******************************************************************************
  * @file    modbus_sensor.h
  * @brief   Modbus RTU 测距传感器驱动（非阻塞）
  ******************************************************************************
  * @attention
  *
  * 本模块通过 USART3(PB10/PB11) 连接 Modbus RTU 测距传感器，提供非阻塞的距离读取接口。
  * 驱动方式：HAL_UART_Transmit 轮询发送 + HAL_UART_Receive_IT 单字节中断接收。
  *
  * 传感器特性：
  * - 传感器常电工作，持续测距，主控需要时发请求读取当前测值
  * - Modbus RTU 格式：地址01 / 功能码03 / 寄存器0x0001 / 数量0x0001
  * - 请求帧：01 03 00 01 00 01 [CRC_L] [CRC_H]  (8字节)
  * - 响应帧：01 03 02 [DATA_H] [DATA_L] [CRC_L] [CRC_H]  (7字节)
  *
  * 使用方式（非阻塞三步法）：
  *   1. Modbus_Sensor_StartRead()    — 发送请求，立即返回
  *   2. Modbus_Sensor_Poll()         — 在状态机循环中轮询，返回1表示数据就绪
  *   3. Modbus_Sensor_GetDistance()  — 取走距离值（mm）
  *
  ******************************************************************************
  */

#ifndef __MODBUS_SENSOR_H__
#define __MODBUS_SENSOR_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "mydefine.h"

/* Exported constants --------------------------------------------------------*/

/** @brief Modbus 传感器从机地址（臂1） */
#define MODBUS_SENSOR_ADDR          0x01U

/** @brief 臂2 传感器从机地址 */
#define MODBUS_SENSOR_ADDR_ARM2     0x02U

/** @brief 机械臂数量（双探头，每臂一套测距缓存） */
#define MODBUS_SENSOR_ARM_COUNT     2U

/** @brief Modbus 功能码：读保持寄存器 */
#define MODBUS_FUNC_READ_HOLDING    0x03U

/** @brief 测距结果寄存器起始地址 */
#define MODBUS_SENSOR_REG_START     0x0001U

/** @brief 读取寄存器数量 */
#define MODBUS_SENSOR_REG_COUNT     0x0001U

/** @brief 请求帧长度（8字节） */
#define MODBUS_REQUEST_LEN          8U

/** @brief 响应帧长度（7字节） */
#define MODBUS_RESPONSE_LEN         7U

/** @brief 读取超时时间（ms），传感器未响应则放弃 */
#define MODBUS_SENSOR_TIMEOUT_MS    500U

/** @brief 两次读取之间最小间隔（ms），避免频繁请求 */
#define MODBUS_SENSOR_INTERVAL_MS   50U

/* Exported types ------------------------------------------------------------*/

/**
  * @brief  Modbus 传感器状态
  */
typedef enum {
    MODBUS_SENSOR_IDLE = 0,      /**< 空闲，未发起读取 */
    MODBUS_SENSOR_WAITING,       /**< 已发送请求，等待响应 */
    MODBUS_SENSOR_DONE,          /**< 响应已接收且校验通过 */
    MODBUS_SENSOR_TIMEOUT,       /**< 超时未收到响应 */
    MODBUS_SENSOR_CRC_ERROR      /**< 收到数据但CRC校验失败 */
} ModbusSensorState_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief  初始化 Modbus 传感器模块
  * @note   内部仅复位状态，USART3 的初始化由 MX_USART3_UART_Init() 完成
  */
void Modbus_Sensor_Init(void);

/**
  * @brief  非阻塞发起一次距离读取
  * @param  arm: 臂号（0=臂1 地址0x01，1=臂2 地址0x02）
  * @note   武装中断接收后轮询发送 Modbus 请求帧
  * @retval 0=成功发出请求, 1=上一次读取尚未完成或发送失败（可重试）
  */
uint8_t Modbus_Sensor_StartRead(uint8_t arm);

/**
  * @brief  轮询传感器响应（非阻塞）
  * @note   在状态机主循环中调用；响应字节由 USART3 中断回调逐字节收帧校验
  * @retval 1=数据已就绪（可调用 GetDistance 取值）
  *         0=仍在等待或超时/错误
  */
uint8_t Modbus_Sensor_Poll(void);

/**
  * @brief  获取最近一次读取的距离值
  * @param  arm: 臂号（0=臂1，1=臂2）
  * @retval 距离值（mm），若读取失败则返回上一次有效值
  */
uint16_t Modbus_Sensor_GetDistance(uint8_t arm);

/**
  * @brief  获取当前传感器状态（全局，不带臂归属）
  * @retval ModbusSensorState_t 枚举值
  * @note   仅供调试/诊断使用。状态机轮询必须用 GetStateFor(arm)，
  *         否则两臂共用一条 485 总线时会读到另一臂的 DONE/TIMEOUT。
  */
ModbusSensorState_t Modbus_Sensor_GetState(void);

/**
  * @brief  按臂查询本次读取状态（带归属校验）
  * @param  arm: 臂号（0=臂1，1=臂2）
  * @retval 若当前请求属于该臂 → 返回真实 s_state；
  *         若属于另一臂 / 总线空闲 / 臂号非法 → 一律返回 MODBUS_SENSOR_IDLE
  * @note   s_state / s_distance_mm 是全局单例：两臂同时测距时，后发起者若
  *         直接用全局 GetState()==DONE 判定，会拿本臂的旧缓存当本次读数。
  *         本接口按 s_active_arm 过滤，保证"谁发起、谁收结果"。
  */
ModbusSensorState_t Modbus_Sensor_GetStateFor(uint8_t arm);

/**
  * @brief  消费本臂的一次终态，释放总线给另一臂
  * @param  arm: 臂号（0=臂1，1=臂2）
  * @note   仅当终态（DONE / TIMEOUT / CRC_ERROR）且属于本臂时清为 IDLE
  *         并释放 s_active_arm；WAITING（请求进行中）不会被打断。
  *         调用方在读到结果或判定失败后必须调用一次，避免 DONE 残留被
  *         下一轮或其他臂误读。距离缓存 s_distance_mm 不受影响。
  */
void Modbus_Sensor_Consume(uint8_t arm);

/**
  * @brief  Modbus CRC-16 校验（多项式 0xA001，初值 0xFFFF）
  * @param  buf: 数据指针
  * @param  len: 数据长度
  * @retval CRC-16 值
  */
uint16_t Modbus_CRC16(uint8_t *buf, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* __MODBUS_SENSOR_H__ */
