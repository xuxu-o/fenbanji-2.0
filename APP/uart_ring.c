/**
 * @file    uart_ring.c
 * @brief   UART 环形缓冲区 + DMA 接口实现，服务 USART1/USART2/USART6
 *
 * @details 本模块只负责“底层串口字节流搬运”，不负责决定业务角色。
 *
 *          当前工程里三路串口资源分别是：
 *          - USART1：固定上位机业务协议
 *          - UART4：根据编译期模式承担“侧链协议”或“本地 Shell”
 *          - USART6：当前保留底层资源，便于后续硬件修复后切回侧链
 *
 *          也就是说，这里看到 UART4/USART6 都初始化了 ring buffer，
 *          不等于业务层会同时拿它们跑同一套协议。真正谁承担侧链角色，
 *          由 APP/mydefine.h 里的 RIVAL_LINK_UART / ENABLE_LOCAL_SHELL 决定。
 *
 *          【接收流程】
 *          1. 使用 HAL_UARTEx_ReceiveToIdle_DMA() 启动 DMA 接收
 *          2. 当接收到数据或检测到空闲线路时，触发中断
 *          3. 中断回调函数将数据推入接收环形缓冲区
 *          4. 自动重新启动 DMA 以接收下一帧数据
 *          5. 应用层通过 uart_ring_read()/uart_ring_getchar() 取字节
 *
 *          【发送流程】
 *          1. 应用层调用 uart_ring_write() 写入发送环形缓冲区
 *          2. 从环形缓冲区取出数据块（最多 128 字节）并发起 DMA 发送
 *          3. 发送完成回调检查剩余数据
 *          4. 如有剩余则继续发送，直到缓冲区为空
 */

#include "uart_ring.h"  /* UART环形缓冲区接口头文件 */
#include "production_uart.h" /* Heartbeat frame metadata for diagnostics */
#include "string.h"     /* 字符串处理函数（strlen） */

/*============================================================================*/
/*                              DMA缓冲区定义                                  */
/*============================================================================*/

/**
 * @brief   单字节接收变量（遗留兼容）
 * 
 * @details 这是早期单字节接收方式的遗留变量，当前系统已改用DMA+环形缓冲区
 *          保留此变量是为了兼容可能引用它的其他模块
 * 
 * @note    当前系统不使用此变量，可以考虑在后续版本中移除
 */
volatile uint8_t rx_data;

/**
 * @brief   USART2 DMA接收缓冲区
 * 
 * @details DMA控制器将接收到的数据直接写入此缓冲区
 *          缓冲区大小为256字节：协议最大帧=10字节开销+128字节payload=138字节，
 *          NORMAL模式下单次ReceiveToIdle传输必须能容纳完整一帧，取2的幂上界256
 */
uint8_t uart2_rx_dma_buffer[256] = {0};

/**
 * @brief   保留的处理缓冲区（当前未使用）
 * 
 * @details 这是为未来扩展预留的缓冲区，当前系统不使用
 *          可能用于数据预处理或协议解析的临时存储
 * 
 * @note    可以考虑在后续版本中移除或重新定义用途
 */
uint8_t uart_dma_buffer[128] = {0};


/*============================================================================*/
/*                              环形缓冲区配置                                 */
/*============================================================================*/

/**
 * @brief   各UART端口的环形缓冲区大小定义
 * 
 * @details 环形缓冲区大小的选择考虑：
 *          - USART2收发各1024字节：容纳多帧协议数据，缓解突发积压
 *          - 2的幂次：优化环形缓冲区的索引计算（使用位运算）
 *          - 内存占用：USART2 RX 1024字节 + TX 1024字节
 *          - 环形缓冲池总内存占用：2048字节 = 2KB
 * 
 * @note    如果需要调整缓冲区大小，建议使用2的幂次（128/256/512/1024）
 *          过小：可能导致数据丢失（接收速度 > 处理速度）
 *          过大：增加RAM占用，并可能增加积压时的排队延迟
 */
#define USART2_RX_RING_SIZE   1024   /* USART2 接收环形缓冲区大小（上位机通讯） */
#define USART2_TX_RING_SIZE   1024   /* USART2 发送环形缓冲区大小（上位机通讯） */

/**
 * @brief   DMA单次发送的最大数据块大小
 * 
 * @details 限制单次DMA传输的数据量，原因：
 *          - 避免长时间占用DMA通道
 *          - 提高发送的实时性（链式发送）
 *          - 匹配DMA缓冲区大小（tx_dma_buf[128]）
 * 
 * @note    如果缓冲区有超过128字节的数据，会分多次发送
 *          每次发送完成后，在回调函数中继续发送剩余数据
 */
#define UART_TX_DMA_CHUNK    128

/*============================================================================*/
/*                              外部变量声明                                   */
/*============================================================================*/

/**
 * @brief   CubeMX生成的DMA句柄（在usart.c中定义）
 *
 * @details 这些DMA句柄由CubeMX自动生成，用于控制DMA传输
 *          每个UART端口对应一个接收DMA通道
 *
 * @note    DMA通道分配（参考STM32F407数据手册）：
 *          - UART4_RX: DMA1_Stream2, Channel 4
 *          - USART1_RX: DMA2_Stream2, Channel 4
 *          - USART6_RX: DMA2_Stream1, Channel 5
 *
 * @warning 不要修改这些句柄的配置，否则可能导致DMA传输失败
 */
extern DMA_HandleTypeDef hdma_usart2_rx;  /* USART2接收DMA句柄 */

/*============================================================================*/
/*                          链路诊断（仅观测，不改行为）                        */
/*============================================================================*/
/* Error counters are evidence for a time window, not proof of a hardware cause. */
#if UART_RING_DIAG_ENABLE
static volatile uint32_t s_err_cb_total = 0U;    /* ErrorCallback 触发总次数 */
static volatile uint32_t s_err_fe = 0U;          /* 帧错误次数 */
static volatile uint32_t s_err_ne = 0U;          /* 噪声错误次数 */
static volatile uint32_t s_err_ore = 0U;         /* 溢出错误次数 */
static volatile uint32_t s_err_pe = 0U;          /* 校验错误次数 */
static volatile uint32_t s_err_dma = 0U;         /* DMA 错误次数 */
static volatile uint32_t s_rx_restart_cnt = 0U;  /* 接收 DMA 重启次数 */
static volatile uint32_t s_last_err_code = 0U;   /* 最近一次错误类型码 */
static volatile uint32_t s_last_err_tick = 0U;   /* 最近一次错误滴答 */

/* ponytail: bounded RAM only; overwritten records are reported on export. */
static uart_diag_event_t s_trace[UART_DIAG_TRACE_CAPACITY];
static uint32_t s_trace_total;
static uint32_t s_trace_overwritten;
static uint32_t s_reset_flags;
static uint32_t s_last_rx_tick;
static uint32_t s_last_hb_tick;
static uint32_t s_last_tx_tick;
static uint32_t s_last_task_tick;
static uint32_t s_last_sample_tick;
static uint8_t s_sample_started;
static uint8_t s_wait_first_rx = 1U;
static uint8_t s_trace_rx_recovery;
#endif

/*============================================================================*/
/*                              数据结构定义                                   */
/*============================================================================*/

/**
 * @brief   UART端口环形缓冲区管理结构体
 * 
 * @details 每个UART端口对应一个此结构体实例，封装了该端口的所有资源：
 *          - UART和DMA句柄：硬件资源引用
 *          - DMA接收缓冲区：DMA直接写入的物理缓冲区
 *          - 收发环形缓冲区：应用层读写的逻辑缓冲区
 *          - 发送状态标志：防止重复启动DMA发送
 * 
 * @note    设计优势：
 *          - 封装性：每个端口的资源独立管理
 *          - 可扩展性：添加新端口只需在s_ports数组中添加配置
 *          - 统一接口：所有端口使用相同的读写函数
 */
typedef struct {
    /* ========== UART外设相关 ========== */
    UART_HandleTypeDef *huart;      /* UART句柄指针（指向huart1/huart2/huart3） */
    DMA_HandleTypeDef  *hdma_rx;    /* 接收DMA句柄指针（指向hdma_usartX_rx） */
    uint8_t            *dma_rx_buf; /* DMA接收缓冲区指针（指向uartX_rx_dma_buffer） */
    uint16_t            dma_rx_len; /* DMA接收缓冲区长度（128字节） */

    /* ========== 接收环形缓冲区 ========== */
    struct rt_ringbuffer rx_rb;     /* 接收环形缓冲区控制块（RT-Thread实现） */
    uint8_t             *rx_pool;   /* 接收缓冲区内存池指针（指向uartX_rx_pool） */
    uint16_t             rx_pool_len; /* 接收缓冲区内存池大小（字节） */

    /* ========== 发送环形缓冲区 ========== */
    struct rt_ringbuffer tx_rb;     /* 发送环形缓冲区控制块（RT-Thread实现） */
    uint8_t             *tx_pool;   /* 发送缓冲区内存池指针（指向uartX_tx_pool） */
    uint16_t             tx_pool_len; /* 发送缓冲区内存池大小（字节） */
    
    /* ========== DMA发送相关 ========== */
    uint8_t              tx_dma_buf[UART_TX_DMA_CHUNK]; /* DMA发送临时缓冲区（128字节） */
    volatile uint8_t     tx_busy;   /* 发送忙标志：1=正在发送，0=空闲 */
#if UART_RING_DIAG_ENABLE
    uint32_t tx_total;
    uint32_t tx_epoch;
    uint32_t tx_dma_begin;
    uint32_t tx_dma_end;
    uint32_t tx_dma_epoch;
    uint32_t tx_trace_begin;
    uint32_t tx_trace_end;
    uint32_t tx_trace_epoch;
#endif
} uart_ring_port_t;

/*============================================================================*/
/*                              静态变量定义                                   */
/*============================================================================*/

/**
 * @brief   各UART端口的环形缓冲区内存池
 *
 * @details 这些静态数组作为环形缓冲区的底层存储空间
 *          每个端口有独立的接收和发送缓冲池
 *
 * @note    内存分配：
 *          - USART2: RX 1024 + TX 1024 = 2048字节（上位机通信）
 *          - 环形缓冲池总计：2KB RAM
 *
 * @warning 这些数组必须是静态全局变量，因为：
 *          1. 生命周期需要贯穿整个程序运行期间
 *          2. 环形缓冲区需要持久化存储空间
 *          3. 不能使用栈空间（函数返回后会被销毁）
 */
static uint8_t usart2_rx_pool[USART2_RX_RING_SIZE];  /* USART2接收缓冲池（上位机通讯） */
static uint8_t usart2_tx_pool[USART2_TX_RING_SIZE];  /* USART2发送缓冲池（上位机通讯） */

/**
 * @brief   UART端口配置数组
 * 
 * @details 静态初始化所有支持的UART端口配置
 *          这是一个配置表，定义了系统中所有UART端口的资源映射
 * 
 * @note    添加新UART端口的步骤：
 *          1. 在CubeMX中配置新的UART外设和DMA
 *          2. 定义DMA缓冲区（如uart4_rx_dma_buffer）
 *          3. 定义环形缓冲池（如uart4_rx_pool, uart4_tx_pool）
 *          4. 在此数组中添加新的配置项
 *          5. 无需修改其他代码（find_port会自动识别）
 * 
 * @example 配置项说明（以UART4为例）：
 *          - &huart4: UART句柄（CubeMX生成）
 *          - &hdma_uart4_rx: DMA句柄（CubeMX生成）
 *          - uart_rx_dma_buffer: DMA物理缓冲区（128字节）
 *          - uart4_rx_pool: 接收环形缓冲池（256字节）
 *          - uart4_tx_pool: 发送环形缓冲池（256字节）
 */
static uart_ring_port_t s_ports[] = {
    /* ========== USART2 配置（上位机业务协议） ========== */
    {
        &huart2,                    /* UART句柄 */
        &hdma_usart2_rx,            /* DMA接收句柄 */
        uart2_rx_dma_buffer,        /* DMA接收缓冲区 */
        sizeof(uart2_rx_dma_buffer), /* DMA缓冲区大小 */
        {0},                        /* 接收环形缓冲区（运行时初始化） */
        usart2_rx_pool,             /* 接收缓冲池 */
        sizeof(usart2_rx_pool),     /* 接收缓冲池大小 */
        {0},                        /* 发送环形缓冲区（运行时初始化） */
        usart2_tx_pool,             /* 发送缓冲池 */
        sizeof(usart2_tx_pool),     /* 发送缓冲池大小 */
        {0},                        /* DMA发送缓冲区 */
        0,                          /* 发送忙标志 */
#if UART_RING_DIAG_ENABLE
        0, 0, 0, 0, 0, 0, 0, 0      /* Diagnostic TX stream positions */
#endif
    },
};

/*============================================================================*/
/*                              内部函数实现                                   */
/*============================================================================*/

/**
 * @brief   根据UART句柄查找对应的端口配置
 * 
 * @details 遍历s_ports数组，查找匹配的UART句柄
 *          这是一个查找表实现，时间复杂度O(n)
 * 
 * @param   huart   UART句柄指针（&huart1/&huart4/&huart6）
 * 
 * @return  找到返回端口配置指针，未找到返回NULL
 * 
 * @note    性能考虑：
 *          - 当前只有3个端口，线性查找足够快
 *          - 如果端口数量增加，可以考虑使用哈希表或二分查找
 * 
 * @example 使用示例：
 *          uart_ring_port_t *p = find_port(&huart1);
 *          if (p) {
 *              // 找到USART1的配置
 *          }
 */
static uart_ring_port_t *find_port(UART_HandleTypeDef *huart) {
    /* 遍历所有配置的端口 */
    for (uint32_t i = 0; i < sizeof(s_ports) / sizeof(s_ports[0]); i++) {
        if (s_ports[i].huart == huart) {
            return &s_ports[i];  /* 找到匹配的端口 */
        }
    }
    return NULL;  /* 未找到 */
}

/**
 * @brief   进入临界区（关闭全局中断）
 * 
 * @details 用于保护环形缓冲区操作，防止中断打断导致数据不一致
 *          使用PRIMASK寄存器控制全局中断使能
 * 
 * @return  返回进入临界区前的PRIMASK值，用于恢复中断状态
 * 
 * @note    临界区保护的必要性：
 *          - 任务和中断可能同时访问环形缓冲区
 *          - 读写指针的更新不是原子操作
 *          - 不加保护会导致数据丢失或覆盖
 * 
 * @warning 临界区应尽量短，避免长时间关闭中断
 *          长时间关闭中断会影响系统实时性
 * 
 * @see     irq_unlock() - 退出临界区
 */
static inline uint32_t irq_lock(void) {
    uint32_t primask = __get_PRIMASK();  /* 保存当前中断状态（0=使能，1=禁用） */
    __disable_irq();                      /* 关闭全局中断（设置PRIMASK=1） */
    return primask;
}

/**
 * @brief   退出临界区（恢复中断状态）
 * 
 * @details 恢复进入临界区前的中断状态
 *          如果之前中断是使能的，则重新使能中断
 * 
 * @param   primask   之前保存的PRIMASK值（由irq_lock返回）
 * 
 * @note    必须与irq_lock配对使用，否则会导致中断状态混乱
 * 
 * @example 典型用法：
 *          uint32_t primask = irq_lock();  // 进入临界区
 *          // ... 访问共享资源 ...
 *          irq_unlock(primask);            // 退出临界区
 */
static inline void irq_unlock(uint32_t primask) {
    __set_PRIMASK(primask);  /* 恢复之前的中断状态 */
}

/* Caller holds irq_lock; the complete record is published before interrupts resume. */
#if UART_RING_DIAG_ENABLE
static void diag_append(uint16_t type, uint16_t source, const uint32_t *data) {
    uart_diag_event_t *event = &s_trace[s_trace_total % UART_DIAG_TRACE_CAPACITY];
    event->id = s_trace_total + 1U;
    event->tick = HAL_GetTick();
    event->type = type;
    event->source = source;
    memcpy(event->data, data, sizeof(event->data));
    if (s_trace_total >= UART_DIAG_TRACE_CAPACITY) {
        s_trace_overwritten++;
    }
    s_trace_total++;
}

static void diag_tx_discontinuity(uart_ring_port_t *p, uint16_t source,
                                   uint32_t lost_bytes) {
    uint32_t data[9] = {0};
    p->tx_epoch++;
    data[0] = lost_bytes;
    data[1] = p->tx_epoch;
    data[2] = p->tx_total;
    diag_append(UART_DIAG_TX_DISCONTINUITY, source, data);
}

static void diag_tx_result(uart_ring_port_t *p, uint16_t type,
                           uint16_t source, HAL_StatusTypeDef result) {
    uint32_t data[9] = {0};
    uint32_t primask = irq_lock();
    data[0] = p->tx_dma_begin;
    data[1] = p->tx_dma_end;
    data[2] = p->tx_dma_epoch;
    data[3] = (uint32_t)result;
    data[4] = (uint32_t)rt_ringbuffer_data_len(&p->tx_rb);
    data[5] = p->huart->gState;
    data[6] = p->huart->RxState;
    diag_append(type, source, data);
    irq_unlock(primask);
}

/* Same HAL call as before; only observes its pre/post state and return value. */
HAL_StatusTypeDef uart_ring_start_rx(UART_HandleTypeDef *huart, uint8_t *buffer,
                                   uint16_t length, uart_diag_source_t source) {
    uint32_t data[9] = {0};
    HAL_StatusTypeDef result;
    data[0] = HAL_GetTick();
    data[2] = huart->RxState;
    data[4] = huart->gState;
    if (huart == &huart2 && source == UART_DIAG_SOURCE_INIT) {
        s_reset_flags = RCC->RSR;
    }
    result = HAL_UARTEx_ReceiveToIdle_DMA(huart, buffer, length);
    if (huart == &huart2 &&
        (source != UART_DIAG_SOURCE_RX_EVENT || result != HAL_OK || s_trace_rx_recovery)) {
        uint32_t primask = irq_lock();
        if (result != HAL_OK) {
            s_trace_rx_recovery = 1U;
        }
        data[1] = (uint32_t)result;
        data[3] = huart->RxState;
        data[5] = huart->gState;
        if (huart->hdmarx != NULL) {
            data[6] = huart->hdmarx->ErrorCode;
            data[7] = __HAL_DMA_GET_COUNTER(huart->hdmarx);
        }
        data[8] = huart->ErrorCode;
        diag_append(UART_DIAG_RX_START, (uint16_t)source, data);
        irq_unlock(primask);
    }
    return result;
}

void uart_ring_diag_task_progress(void) {
    uint32_t primask = irq_lock();
    s_last_task_tick = HAL_GetTick();
    irq_unlock(primask);
}

void uart_ring_diag_heartbeat(uint8_t address, uint16_t sequence, uint8_t command) {
    uint32_t data[9] = {0};
    uint32_t primask = irq_lock();
    s_last_hb_tick = HAL_GetTick();
    data[0] = ((uint32_t)address << 16) | sequence;
    data[1] = s_last_rx_tick;
    data[2] = s_last_task_tick;
    data[3] = command;
    diag_append(UART_DIAG_HEARTBEAT_RX, UART_DIAG_SOURCE_TASK, data);
    s_trace_rx_recovery = 0U;
    irq_unlock(primask);
}

void uart_ring_diag_sample(void) {
    uint32_t data[9];
    uint32_t primask = irq_lock();
    uint32_t now = HAL_GetTick();
    uart_ring_port_t *p = &s_ports[0];
    if (s_sample_started && (uint32_t)(now - s_last_sample_tick) < 1000U) {
        irq_unlock(primask);
        return;
    }
    s_sample_started = 1U;
    s_last_sample_tick = now;
    data[0] = s_err_cb_total;
    data[1] = s_err_fe;
    data[2] = s_err_ne;
    data[3] = s_err_ore;
    data[4] = s_err_pe;
    data[5] = s_err_dma;
    data[6] = s_rx_restart_cnt;
    data[7] = s_last_err_code;
    data[8] = s_last_err_tick;
    diag_append(UART_DIAG_COUNTERS, UART_DIAG_SOURCE_TASK, data);
    data[0] = s_last_rx_tick;
    data[1] = s_last_hb_tick;
    data[2] = s_last_tx_tick;
    data[3] = s_last_task_tick;
    data[4] = p->huart->RxState;
    data[5] = p->huart->gState;
    data[6] = p->tx_busy;
    data[7] = p->tx_epoch;
    data[8] = (uint32_t)rt_ringbuffer_data_len(&p->rx_rb);
    diag_append(UART_DIAG_PROGRESS, UART_DIAG_SOURCE_TASK, data);
    irq_unlock(primask);
}

uint16_t uart_ring_get_trace(uint32_t after_id, uint32_t end_id,
                             uart_diag_trace_page_t *page) {
    uint32_t primask;
    uint32_t cursor;
    if (page == NULL) {
        return 0U;
    }
    memset(page, 0, sizeof(*page));
    primask = irq_lock();
    page->version = UART_DIAG_TRACE_VERSION;
    page->record_size = (uint8_t)sizeof(uart_diag_event_t);
    page->now_tick = HAL_GetTick();
    page->oldest_id = s_trace_total == 0U ? 0U :
        (s_trace_total > UART_DIAG_TRACE_CAPACITY ?
         s_trace_total - UART_DIAG_TRACE_CAPACITY + 1U : 1U);
    page->end_id = (end_id == 0U || end_id > s_trace_total) ? s_trace_total : end_id;
    page->overwritten = s_trace_overwritten;
    page->reset_flags = s_reset_flags;
    page->tx_epoch = s_ports[0].tx_epoch;
    cursor = after_id;
    if (after_id > s_trace_total || end_id > s_trace_total) {
        page->flags |= UART_DIAG_TRACE_AHEAD;
    }
    if (page->oldest_id != 0U && cursor < page->oldest_id - 1U) {
        if (after_id != 0U) {
            page->flags |= UART_DIAG_TRACE_LOST;
        }
        cursor = page->oldest_id - 1U;
    }
    while (cursor < page->end_id && page->count < UART_DIAG_TRACE_PAGE_EVENTS) {
        cursor++;
        page->events[page->count++] = s_trace[(cursor - 1U) % UART_DIAG_TRACE_CAPACITY];
    }
    page->next_after = cursor;
    irq_unlock(primask);
    return (uint16_t)(32U + page->count * sizeof(uart_diag_event_t));
}
#else
HAL_StatusTypeDef uart_ring_start_rx(UART_HandleTypeDef *huart, uint8_t *buffer,
                                   uint16_t length, uart_diag_source_t source) {
    (void)source;
    return HAL_UARTEx_ReceiveToIdle_DMA(huart, buffer, length);
}
#endif

/**
 * @brief   启动DMA发送（内部函数）
 * 
 * @details 从发送环形缓冲区取出数据，通过DMA发送。
 *          如果当前正在发送或缓冲区为空，则直接返回。
 * 
 * @param   p   端口配置指针
 */
static void uart_ring_kick_tx(uart_ring_port_t *p) {
    HAL_StatusTypeDef result;
    /* 如果正在发送，直接返回，等待发送完成回调继续发送 */
    if (p->tx_busy) {
        return;
    }

    /* 进入临界区，检查并获取待发送数据 */
    uint32_t primask = irq_lock();
    rt_size_t pending = rt_ringbuffer_data_len(&p->tx_rb);
    
    /* 缓冲区为空，无需发送 */
    if (pending == 0) {
        irq_unlock(primask);
        return;
    }
    
    /* 限制单次发送大小，避免超出DMA缓冲区 */
    if (pending > UART_TX_DMA_CHUNK) {
        pending = UART_TX_DMA_CHUNK;
    }
    
    /* 从环形缓冲区取出数据到DMA发送缓冲区 */
#if UART_RING_DIAG_ENABLE
    p->tx_dma_begin = p->tx_total - (uint32_t)rt_ringbuffer_data_len(&p->tx_rb);
    p->tx_dma_end = p->tx_dma_begin + (uint32_t)pending;
    p->tx_dma_epoch = p->tx_epoch;
#endif
    rt_ringbuffer_get(&p->tx_rb, p->tx_dma_buf, (rt_uint16_t)pending);
    irq_unlock(primask);

    /* 启动DMA发送 */
    result = HAL_UART_Transmit_DMA(p->huart, p->tx_dma_buf, (uint16_t)pending);
    if (result == HAL_OK) {
        p->tx_busy = 1;  /* 标记为发送中 */
    } else {
#if UART_RING_DIAG_ENABLE
        diag_tx_result(p, UART_DIAG_TX_FAILED, UART_DIAG_SOURCE_TX_KICK, result);
#endif
        /* 发送启动失败，将数据重新放回缓冲区，避免数据丢失 */
        primask = irq_lock();
#if UART_RING_DIAG_ENABLE
        diag_tx_discontinuity(p, UART_DIAG_SOURCE_TX_KICK, 0U);
        p->tx_total += (uint32_t)pending;
#endif
        rt_ringbuffer_put_force(&p->tx_rb, p->tx_dma_buf, (rt_uint16_t)pending);
        irq_unlock(primask);
        p->tx_busy = 0;
    }
}

/*============================================================================*/
/*                              公开接口实现                                   */
/*============================================================================*/

/**
 * @brief   初始化UART环形缓冲区模块
 */
void uart_ring_init(void) {
    /* 遍历所有配置的UART端口进行初始化 */
    for (uint32_t i = 0; i < sizeof(s_ports) / sizeof(s_ports[0]); i++) {
        uart_ring_port_t *p = &s_ports[i];

        /* 初始化收发环形缓冲区 */
        rt_ringbuffer_init(&p->rx_rb, p->rx_pool, p->rx_pool_len);
        rt_ringbuffer_init(&p->tx_rb, p->tx_pool, p->tx_pool_len);
        p->tx_busy = 0;

        /* DMA接收已在usart.c的MX_USART2_UART_Init()中启动 */
        /* 不在这里重复启动，避免冲突 */
    }
}

/**
 * @brief   从接收缓冲区读取数据
 */
rt_size_t uart_ring_read(UART_HandleTypeDef *huart, uint8_t *buf, rt_uint16_t len) {
    uart_ring_port_t *p = find_port(huart);
    if (!p || len == 0) {
        return 0;
    }
    
    /* 临界区保护，从环形缓冲区读取数据 */
    uint32_t primask = irq_lock();
    rt_size_t got = rt_ringbuffer_get(&p->rx_rb, buf, len);
    irq_unlock(primask);
    
    return got;
}

/**
 * @brief   从接收缓冲区读取单个字符
 */
rt_size_t uart_ring_getchar(UART_HandleTypeDef *huart, uint8_t *ch) {
    return uart_ring_read(huart, ch, 1);
}

/**
 * @brief   获取接收缓冲区中可读数据量
 */
rt_size_t uart_ring_rx_available(UART_HandleTypeDef *huart) {
    uart_ring_port_t *p = find_port(huart);
    if (!p) return 0;
    
    uint32_t primask = irq_lock();
    rt_size_t n = rt_ringbuffer_data_len(&p->rx_rb);
    irq_unlock(primask);
    
    return n;
}

/**
 * @brief   发送数据（写入发送缓冲区）
 */
HAL_StatusTypeDef uart_ring_write(UART_HandleTypeDef *huart, const uint8_t *data, rt_uint16_t len) {
    uart_ring_port_t *p = find_port(huart);
    if (!p || !data || len == 0) {
        return HAL_ERROR;
    }

    /* 将数据写入发送环形缓冲区（强制写入，满时覆盖旧数据） */
    uint32_t primask = irq_lock();
#if UART_RING_DIAG_ENABLE
    uint32_t pending = (uint32_t)rt_ringbuffer_data_len(&p->tx_rb);
    if (pending + len > p->tx_pool_len) {
        diag_tx_discontinuity(p, UART_DIAG_SOURCE_TASK,
                              pending + len - p->tx_pool_len);
    }
    p->tx_total += len;
#endif
    rt_ringbuffer_put_force(&p->tx_rb, data, len);
#if UART_RING_DIAG_ENABLE
    /* The host serializes trace requests. Suppress completion records for pure
     * trace-reply chunks so exporting history does not overwrite unread history. */
    if (len >= 11U && data[0] == 0xAAU && data[1] == 0x55U && data[6] == 0xF4U &&
        len == 11U + data[7] + ((uint16_t)data[8] << 8)) {
        p->tx_trace_begin = p->tx_total - len;
        p->tx_trace_end = p->tx_total;
        p->tx_trace_epoch = p->tx_epoch;
    }
    /* Record both legacy and combined heartbeat ranges for TX correlation. */
    if (len >= 11U && data[0] == UART_FRAME_HEADER_1 && data[1] == UART_FRAME_HEADER_2 &&
        data[8] == 0U &&
        ((data[6] == (CMD_HEARTBEAT | 0x80U) && len == 17U && data[7] == 6U) ||
         (data[6] == (CMD_HEARTBEAT_ALL | 0x80U) &&
          len == UART_HEARTBEAT_ALL_PAYLOAD_LEN + 11U &&
          data[7] == UART_HEARTBEAT_ALL_PAYLOAD_LEN))) {
        uint32_t values[9] = {0};
        values[0] = ((uint32_t)data[3] << 16) | data[4] | ((uint32_t)data[5] << 8);
        values[1] = p->tx_total - len;
        values[2] = p->tx_total;
        values[3] = p->tx_epoch;
        values[4] = data[6] & 0x7FU;
        diag_append(UART_DIAG_HEARTBEAT_QUEUED, UART_DIAG_SOURCE_TASK, values);
    }
#endif
    irq_unlock(primask);

    /* 尝试启动DMA发送 */
    uart_ring_kick_tx(p);
    return HAL_OK;
}

/**
 * @brief   尝试整帧入队，保留普通业务空间；不足时返回 HAL_BUSY，不覆盖旧数据
 */
HAL_StatusTypeDef uart_ring_try_write(UART_HandleTypeDef *huart, const uint8_t *data,
                                     rt_uint16_t len, rt_uint16_t reserve) {
    uart_ring_port_t *p = find_port(huart);
    uint32_t primask;
    rt_size_t written;
    rt_size_t pending;
    if (!p || !data || len == 0U || (uint32_t)len + reserve > p->tx_pool_len) {
        return HAL_ERROR;
    }
    primask = irq_lock();
    pending = rt_ringbuffer_data_len(&p->tx_rb);
    if ((uint32_t)pending + len + reserve > p->tx_pool_len) {
        irq_unlock(primask);
        return HAL_BUSY;
    }
    written = rt_ringbuffer_put(&p->tx_rb, data, len);
#if UART_RING_DIAG_ENABLE
    p->tx_total += written;
#endif
    irq_unlock(primask);
    if (written != len) {
        return HAL_ERROR;
    }
    uart_ring_kick_tx(p);
    return HAL_OK;
}

/**
 * @brief   发送字符串
 */
HAL_StatusTypeDef uart_ring_write_str(UART_HandleTypeDef *huart, const char *str) {
    if (!str) return HAL_ERROR;
    
    size_t len = strlen(str);
    if (len == 0) return HAL_OK;
    
    /* 限制最大长度，防止溢出 */
    if (len > UINT16_MAX) len = UINT16_MAX;
    
    return uart_ring_write(huart, (const uint8_t *)str, (rt_uint16_t)len);
}

/*============================================================================*/
/*                              HAL回调函数                                    */
/*============================================================================*/

/**
 * @brief   UART接收事件回调函数（HAL库回调）
 * 
 * @details 当DMA接收完成或检测到空闲线路时，HAL库调用此函数。
 *          本函数将接收到的数据推入环形缓冲区，并重新启动DMA接收。
 * 
 * @param   huart   UART句柄指针
 * @param   Size    本次接收到的数据字节数
 * 
 * @note    此函数在中断上下文中执行，应尽量简短
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    uart_ring_port_t *p = find_port(huart);
    if (!p) return;

    /* 安全检查：限制Size不超过DMA缓冲区大小 */
    if (Size > p->dma_rx_len) {
        Size = p->dma_rx_len;
    }

    /* 将接收到的数据推入环形缓冲区（强制写入，满时覆盖旧数据） */
    uint32_t primask = irq_lock();
#if UART_RING_DIAG_ENABLE
    {
        uint32_t now = HAL_GetTick();
        if (s_wait_first_rx || (uint32_t)(now - s_last_rx_tick) >= 3000U) {
            uint32_t data[9] = {0};
            data[0] = Size;
            data[1] = huart->RxState;
            data[2] = huart->ErrorCode;
            data[3] = s_last_rx_tick;
            diag_append(UART_DIAG_RX_RESUMED, UART_DIAG_SOURCE_RX_EVENT, data);
            s_wait_first_rx = 0U;
            s_trace_rx_recovery = 1U;
        }
        s_last_rx_tick = now;
    }
#endif
    rt_ringbuffer_put_force(&p->rx_rb, p->dma_rx_buf, Size);
    irq_unlock(primask);

    /* 重新启动DMA接收，准备接收下一帧数据 */
    uart_ring_start_rx(huart, p->dma_rx_buf, p->dma_rx_len, UART_DIAG_SOURCE_RX_EVENT);
    __HAL_DMA_DISABLE_IT(p->hdma_rx, DMA_IT_HT);  /* 禁用半传输中断 */
}

/**
 * @brief   UART发送完成回调函数（HAL库回调）
 * 
 * @details 当DMA发送完成时，HAL库调用此函数。
 *          本函数检查发送缓冲区是否还有数据，如有则继续发送。
 * 
 * @param   huart   UART句柄指针
 * 
 * @note    此函数在中断上下文中执行，应尽量简短
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    uart_ring_port_t *p = find_port(huart);
    HAL_StatusTypeDef result;
    if (!p) return;

    /* 检查发送缓冲区是否还有待发送数据 */
    uint32_t primask = irq_lock();
#if UART_RING_DIAG_ENABLE
    s_last_tx_tick = HAL_GetTick();
    if (!(p->tx_trace_end != p->tx_trace_begin &&
          p->tx_dma_epoch == p->tx_trace_epoch &&
          (uint32_t)(p->tx_dma_begin - p->tx_trace_begin) <
              (uint32_t)(p->tx_trace_end - p->tx_trace_begin) &&
          (uint32_t)(p->tx_dma_end - p->tx_trace_begin) <=
              (uint32_t)(p->tx_trace_end - p->tx_trace_begin))) {
        diag_tx_result(p, UART_DIAG_TX_COMPLETE, UART_DIAG_SOURCE_TX_CHAIN, HAL_OK);
    }
#endif
    rt_size_t pending = rt_ringbuffer_data_len(&p->tx_rb);
    
    /* 限制单次发送大小 */
    if (pending > UART_TX_DMA_CHUNK) {
        pending = UART_TX_DMA_CHUNK;
    }

    /* 缓冲区为空，标记发送完成 */
    if (pending == 0) {
        p->tx_busy = 0;
        irq_unlock(primask);
        return;
    }

    /* 取出数据继续发送 */
#if UART_RING_DIAG_ENABLE
    p->tx_dma_begin = p->tx_total - (uint32_t)rt_ringbuffer_data_len(&p->tx_rb);
    p->tx_dma_end = p->tx_dma_begin + (uint32_t)pending;
    p->tx_dma_epoch = p->tx_epoch;
#endif
    rt_ringbuffer_get(&p->tx_rb, p->tx_dma_buf, (rt_uint16_t)pending);
    irq_unlock(primask);

    /* 启动下一次DMA发送 */
    result = HAL_UART_Transmit_DMA(huart, p->tx_dma_buf, (uint16_t)pending);
    if (result == HAL_OK) {
        p->tx_busy = 1;
    } else {
#if UART_RING_DIAG_ENABLE
        diag_tx_result(p, UART_DIAG_TX_FAILED, UART_DIAG_SOURCE_TX_CHAIN, result);
        primask = irq_lock();
        diag_tx_discontinuity(p, UART_DIAG_SOURCE_TX_CHAIN, (uint32_t)pending);
        irq_unlock(primask);
#endif
        p->tx_busy = 0;  /* 发送失败，标记为空闲 */
    }
}

/**
 * @brief   UART错误回调函数（HAL库回调）
 * 
 * @details 当USART发生帧错误/噪声/溢出等通信错误时（RS485总线方向切换
 *          毛刺、总线空闲噪声均可能触发），HAL库会中止接收DMA并调用本函数。
 *          必须在此重新启动空闲中断DMA接收，否则接收链将永久停止，
 *          表现为上位机报"通信中断"且重连无应答。
 *          同时复位发送忙标志：错误中止后若tx_busy残留为1，后续发送
 *          将被永久阻塞；误复位时由kick_tx的HAL_BUSY回退机制兜底，不丢数据。
 * 
 * @param   huart   UART句柄指针
 * 
 * @note    此函数在中断上下文中执行，应尽量简短
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    uart_ring_port_t *p = find_port(huart);
    if (!p) return;

    /* ===== 诊断计数（仅观测，不改行为） ===== */
#if UART_RING_DIAG_ENABLE
    {
        uint32_t primask = irq_lock();
        uint32_t code = huart->ErrorCode;
        s_err_cb_total++;
        s_last_err_code = code;
        s_last_err_tick = HAL_GetTick();
        if (code & HAL_UART_ERROR_FE)  { s_err_fe++;  }
        if (code & HAL_UART_ERROR_NE)  { s_err_ne++;  }
        if (code & HAL_UART_ERROR_ORE) { s_err_ore++; }
        if (code & HAL_UART_ERROR_PE)  { s_err_pe++;  }
        if (code & HAL_UART_ERROR_DMA) { s_err_dma++; }
        {
            uint32_t data[9] = {0};
            data[0] = code;
            data[1] = huart->RxState;
            data[2] = huart->gState;
            data[3] = p->tx_busy;
            data[4] = s_last_rx_tick;
            data[5] = s_last_hb_tick;
            data[6] = s_last_tx_tick;
            data[7] = s_last_task_tick;
            data[8] = p->tx_epoch;
            diag_append(UART_DIAG_ERROR, UART_DIAG_SOURCE_ERROR, data);
        }
        s_wait_first_rx = 1U;
        s_trace_rx_recovery = 1U;
        if (p->tx_busy) {
            diag_tx_discontinuity(p, UART_DIAG_SOURCE_ERROR, 0U);
        }
        irq_unlock(primask);
    }
#endif

    /* 错误中止后发送可能挂起，复位忙标志避免发送链永久阻塞 */
    p->tx_busy = 0;

    /* 重新启动空闲中断DMA接收，恢复接收链 */
    uart_ring_start_rx(huart, p->dma_rx_buf, p->dma_rx_len, UART_DIAG_SOURCE_ERROR);
    __HAL_DMA_DISABLE_IT(p->hdma_rx, DMA_IT_HT);  /* 禁用半传输中断 */

    /* 诊断：记录一次接收链重启 */
#if UART_RING_DIAG_ENABLE
    s_rx_restart_cnt++;
#endif
}

/**
 * @brief   读取 USART2 链路诊断快照（纯只读，不影响通讯行为）
 */
#if UART_RING_DIAG_ENABLE
HAL_StatusTypeDef uart_ring_get_diag(uart_ring_diag_t *diag) {
    if (diag == NULL) {
        return HAL_ERROR;
    }

    /* 关中断读取，保证 32 位读在多任务/中断下的一致性 */
    uint32_t primask = irq_lock();
    diag->err_cb_total    = s_err_cb_total;
    diag->err_fe          = s_err_fe;
    diag->err_ne          = s_err_ne;
    diag->err_ore         = s_err_ore;
    diag->err_pe          = s_err_pe;
    diag->err_dma         = s_err_dma;
    diag->rx_restart_cnt  = s_rx_restart_cnt;
    diag->last_err_code   = s_last_err_code;
    diag->last_err_tick   = s_last_err_tick;
    irq_unlock(primask);

    return HAL_OK;
}
#endif
