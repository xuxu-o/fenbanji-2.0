/**
 * @file    uart_ring.h
 * @brief   UART环形缓冲区 + DMA辅助接口，支持USART1/USART2/USART3
 *
 * @details 本模块提供基于环形缓冲区的UART收发功能，结合DMA实现高效的数据传输。
 *          主要特性：
 *          - 接收：使用ReceiveToIdle DMA模式，支持不定长数据接收
 *          - 发送：应用层写入环形缓冲区，DMA自动分块发送
 *          - 支持多个UART端口（USART1、USART2、USART3）
 *
 * @note    使用前需调用 uart_ring_init() 进行初始化
 * @note    外部变量声明在 mydefine.h 中
 */

#ifndef __UART_RING_H__
#define __UART_RING_H__

#include "usart.h"
#include "ringbuffer.h"

/*============================================================================*/
/*                              函数声明                                       */
/*============================================================================*/

/**
 * @brief   初始化UART环形缓冲区模块
 * 
 * @details 该函数完成以下工作：
 *          1. 初始化所有UART端口的收发环形缓冲区
 *          2. 启动DMA接收（ReceiveToIdle模式）
 * 
 * @note    应在系统初始化时调用一次
 */
void uart_ring_init(void);

/*----------------------------------------------------------------------------*/
/*                            接收相关函数                                     */
/*----------------------------------------------------------------------------*/

/**
 * @brief   从指定UART的接收缓冲区读取数据
 * 
 * @param   huart   UART句柄指针（如 &huart1, &huart2）
 * @param   buf     用于存放读取数据的缓冲区指针
 * @param   len     期望读取的字节数
 * 
 * @return  实际读取的字节数（可能小于len，取决于缓冲区中的数据量）
 */
rt_size_t uart_ring_read(UART_HandleTypeDef *huart, uint8_t *buf, rt_uint16_t len);

/**
 * @brief   获取指定UART接收缓冲区中可读取的数据字节数
 * 
 * @param   huart   UART句柄指针
 * 
 * @return  缓冲区中可读取的字节数
 */
rt_size_t uart_ring_rx_available(UART_HandleTypeDef *huart);

/**
 * @brief   从指定UART的接收缓冲区读取单个字符
 * 
 * @param   huart   UART句柄指针
 * @param   ch      用于存放读取字符的指针
 * 
 * @return  成功读取返回1，缓冲区为空返回0
 */
rt_size_t uart_ring_getchar(UART_HandleTypeDef *huart, uint8_t *ch);

/*----------------------------------------------------------------------------*/
/*                            发送相关函数                                     */
/*----------------------------------------------------------------------------*/

/**
 * @brief   通过指定UART发送数据（非阻塞）
 * 
 * @details 数据首先写入发送环形缓冲区，然后由DMA自动发送。
 *          如果缓冲区已满，会强制覆盖旧数据。
 * 
 * @param   huart   UART句柄指针
 * @param   data    待发送数据的指针
 * @param   len     待发送数据的字节数
 * 
 * @return  HAL_OK: 成功写入缓冲区
 *          HAL_ERROR: 参数错误
 */
HAL_StatusTypeDef uart_ring_write(UART_HandleTypeDef *huart, const uint8_t *data, rt_uint16_t len);

/**
 * @brief   通过指定UART发送字符串（非阻塞）
 * 
 * @param   huart   UART句柄指针
 * @param   str     以'\0'结尾的字符串指针
 * 
 * @return  HAL_OK: 成功
 *          HAL_ERROR: 参数错误
 */
HAL_StatusTypeDef uart_ring_write_str(UART_HandleTypeDef *huart, const char *str);

#endif /* __UART_RING_H__ */
