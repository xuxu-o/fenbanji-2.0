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

/** @brief Modbus 传感器从机地址 */
#define MODBUS_SENSOR_ADDR          0x01U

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
  * @note   武装中断接收后轮询发送 Modbus 请求帧
  * @retval 0=成功发出请求, 1=上一次读取尚未完成或发送失败（可重试）
  */
uint8_t Modbus_Sensor_StartRead(void);

/**
  * @brief  轮询传感器响应（非阻塞）
  * @note   在状态机主循环中调用；响应字节由 USART3 中断回调逐字节收帧校验
  * @retval 1=数据已就绪（可调用 GetDistance 取值）
  *         0=仍在等待或超时/错误
  */
uint8_t Modbus_Sensor_Poll(void);

/**
  * @brief  获取最近一次读取的距离值
  * @retval 距离值（mm），若读取失败则返回上一次有效值
  */
uint16_t Modbus_Sensor_GetDistance(void);

/**
  * @brief  获取当前传感器状态
  * @retval ModbusSensorState_t 枚举值
  */
ModbusSensorState_t Modbus_Sensor_GetState(void);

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
