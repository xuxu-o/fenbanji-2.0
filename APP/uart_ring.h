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

/* Set to 1 when RS485 diagnostics are needed; normal firmware keeps them off. */
#ifndef UART_RING_DIAG_ENABLE
#define UART_RING_DIAG_ENABLE 0
#endif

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
/* Optional telemetry: never overwrite queued traffic; reserve space for command replies. */
HAL_StatusTypeDef uart_ring_try_write(UART_HandleTypeDef *huart, const uint8_t *data,
                                     rt_uint16_t len, rt_uint16_t reserve);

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

/*----------------------------------------------------------------------------*/
/*                         诊断相关（仅观测，不改行为）                          */
/*----------------------------------------------------------------------------*/

/**
 * @brief   UART 链路诊断快照（只读，供上位机/本地排查 RS485 断链用）
 *
 * @details 累计计数只提供排查线索；逐次恢复过程通过事件查询读取。
 */
typedef struct {
    uint32_t err_cb_total;      /**< ErrorCallback 累计触发次数 */
    uint32_t err_fe;            /**< 帧错误(FE)次数：自动方向切换毛刺的典型表现 */
    uint32_t err_ne;            /**< 噪声错误(NE)次数 */
    uint32_t err_ore;           /**< 溢出错误(ORE)次数 */
    uint32_t err_pe;            /**< 校验错误(PE)次数 */
    uint32_t err_dma;           /**< DMA 错误次数 */
    uint32_t rx_restart_cnt;    /**< 错误回调中的接收 DMA 重启尝试次数，不代表成功 */
    uint32_t last_err_code;     /**< 最近一次错误类型码（huart->ErrorCode 原始值） */
    uint32_t last_err_tick;     /**< 最近一次错误触发的系统滴答（HAL_GetTick） */
} uart_ring_diag_t;

/**
 * @brief   读取 USART2（上位机通讯口）的链路诊断快照
 * @param   diag  输出结构体指针（调用方提供）
 * @return  HAL_OK 成功；参数为空返回 HAL_ERROR
 * @note    纯只读，不影响通讯行为
 */
#if UART_RING_DIAG_ENABLE
HAL_StatusTypeDef uart_ring_get_diag(uart_ring_diag_t *diag);
#endif

/* 0x74/F4: bounded RAM history. All wire integers are little-endian. */
#define UART_DIAG_TRACE_CAPACITY    256U
#define UART_DIAG_TRACE_PAGE_EVENTS 2U
#define UART_DIAG_TRACE_VERSION     1U
#define UART_DIAG_TRACE_LOST        0x01U
#define UART_DIAG_TRACE_AHEAD       0x02U

typedef enum {
    UART_DIAG_COUNTERS = 1,
    UART_DIAG_PROGRESS,
    UART_DIAG_ERROR,
    UART_DIAG_RX_START,
    UART_DIAG_RX_RESUMED,
    UART_DIAG_HEARTBEAT_RX,
    UART_DIAG_HEARTBEAT_QUEUED,
    UART_DIAG_TX_COMPLETE,
    UART_DIAG_TX_FAILED,
    UART_DIAG_TX_DISCONTINUITY
} uart_diag_event_type_t;

typedef enum {
    UART_DIAG_SOURCE_INIT = 0,
    UART_DIAG_SOURCE_RX_EVENT,
    UART_DIAG_SOURCE_ERROR,
    UART_DIAG_SOURCE_TASK,
    UART_DIAG_SOURCE_TX_KICK,
    UART_DIAG_SOURCE_TX_CHAIN
} uart_diag_source_t;

typedef struct {
    uint32_t id;
    uint32_t tick;
    uint16_t type;
    uint16_t source;
    uint32_t data[9];
} uart_diag_event_t; /* 48 bytes */

typedef struct {
    uint8_t version;
    uint8_t record_size;
    uint8_t count;
    uint8_t flags;
    uint32_t now_tick;
    uint32_t oldest_id;
    uint32_t end_id;       /* Fixed export boundary; echo in subsequent requests. */
    uint32_t next_after;   /* Exclusive cursor for the next page. */
    uint32_t overwritten;
    uint32_t reset_flags;  /* RCC->RSR captured before main clears reset flags. */
    uint32_t tx_epoch;     /* Changes when TX byte-position association is lost. */
    uart_diag_event_t events[UART_DIAG_TRACE_PAGE_EVENTS];
} uart_diag_trace_page_t; /* 32-byte header + at most 2 records = 128 bytes */

typedef char uart_diag_event_size_check[(sizeof(uart_diag_event_t) == 48U) ? 1 : -1];
typedef char uart_diag_page_size_check[(sizeof(uart_diag_trace_page_t) == 128U) ? 1 : -1];

HAL_StatusTypeDef uart_ring_start_rx(UART_HandleTypeDef *huart, uint8_t *buffer,
                                   uint16_t length, uart_diag_source_t source);
#if UART_RING_DIAG_ENABLE
void uart_ring_diag_sample(void);
void uart_ring_diag_task_progress(void);
void uart_ring_diag_heartbeat(uint8_t address, uint16_t sequence, uint8_t command);
uint16_t uart_ring_get_trace(uint32_t after_id, uint32_t end_id,
                             uart_diag_trace_page_t *page);
#endif

#endif /* __UART_RING_H__ */
