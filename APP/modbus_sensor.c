/**
  ******************************************************************************
  * @file    modbus_sensor.c
  * @brief   Modbus RTU 测距传感器驱动实现（非阻塞，轮询发送 + 单字节中断接收）
  ******************************************************************************
  * @attention
  *
  * 实现要点（2026-08 重构，对齐参考工程 PCB SPLITTER2.0 的已验证方案）：
  * - 发送：HAL_UART_Transmit() 轮询阻塞发送（8字节@115200约0.7ms，调用点均在电机静止等待段）
  * - 接收：HAL_UART_Receive_IT() 单字节中断接收，RxCpltCallback 内逐字节收帧+校验
  * - 超时：基于 HAL_GetTick() 计时，Poll 中判定，超时自动放弃
  * - CRC：CRC-16/MODBUS（多项式0xA001，初值0xFFFF），与传感器端一致
  *
  * 历史说明：旧实现走 uart_ring（DMA 链路），但 uart_ring 端口表只注册了 USART2，
  * USART3 收发被静默丢弃，且全工程无人武装 USART3 接收，测距链路从未打通。
  * 本驱动不再依赖 uart_ring。
  *
  * 传感器数据流：
  *   主控发送: 01 03 00 01 00 01 [CRC_L] [CRC_H]
  *   传感器回复: 01 03 02 [DIST_H] [DIST_L] [CRC_L] [CRC_H]
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "modbus_sensor.h"

/*============================================================================*/
/*                              私有变量                                       */
/*============================================================================*/

/** @brief 当前状态（ISR 与任务上下文共享） */
static volatile ModbusSensorState_t s_state = MODBUS_SENSOR_IDLE;

/** @brief 当前正在读哪一臂（0=臂1，1=臂2，0xFF=空闲），用于响应归属与串行互斥 */
static volatile uint8_t s_active_arm = 0xFFU;

/** @brief 当前请求的从机地址（按 s_active_arm 决定，ISR 校验用） */
static volatile uint8_t s_active_addr = MODBUS_SENSOR_ADDR;

/** @brief 响应接收缓冲区（ISR 写入） */
static volatile uint8_t s_rx_buf[MODBUS_RESPONSE_LEN];

/** @brief 响应接收计数（ISR 写入） */
static volatile uint8_t s_rx_cnt = 0;

/** @brief 单字节中断接收暂存（ISR 写入） */
static uint8_t s_rx_byte = 0;

/** @brief 发送请求时的时间戳（用于超时判断） */
static uint32_t s_request_tick = 0;

/** @brief 最近一次有效距离值（mm），每臂一份（ISR 写入/任务读取，16位对齐写原子） */
static volatile uint16_t s_distance_mm[MODBUS_SENSOR_ARM_COUNT] = {0U, 0U};

/*============================================================================*/
/*                              CRC-16 实现                                   */
/*============================================================================*/

/**
  * @brief  Modbus CRC-16 校验
  * @note   多项式 0xA001，初值 0xFFFF（标准 Modbus RTU CRC）
  */
uint16_t Modbus_CRC16(uint8_t *buf, uint8_t len)
{
    uint16_t crc = 0xFFFF;
    uint8_t i, j;
    for (i = 0; i < len; i++) {
        crc ^= buf[i];
        for (j = 0; j < 8; j++) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/*============================================================================*/
/*                              公开接口实现                                   */
/*============================================================================*/

/**
  * @brief  初始化 Modbus 传感器模块
  */
void Modbus_Sensor_Init(void)
{
    s_state = MODBUS_SENSOR_IDLE;
    s_active_arm = 0xFFU;
    s_active_addr = MODBUS_SENSOR_ADDR;
    s_rx_cnt = 0;
    s_request_tick = 0;
    s_distance_mm[0] = 0U;
    s_distance_mm[1] = 0U;
}

/**
  * @brief  非阻塞发起一次距离读取
  * @note   先武装单字节中断接收，再轮询阻塞发送请求帧；
  *         响应字节由 HAL_UART_RxCpltCallback 逐字节收集校验。
  *         只在 WAITING 时拒绝；终态（DONE/TIMEOUT/CRC_ERROR）允许被新请求
  *         直接覆盖，作为"调用方漏调 Consume 也不会死锁"的兜底。
  *         结果归属由 GetStateFor(arm) 按 s_active_arm 校验，覆盖不会串读。
  * @retval 0=成功发出请求, 1=上一次读取尚未完成或发送失败（可重试）
  */
uint8_t Modbus_Sensor_StartRead(uint8_t arm)
{
    uint8_t addr;

    if (arm >= MODBUS_SENSOR_ARM_COUNT) {
        return 1;   /* 非法臂号 */
    }

    /* 上一次还没完成，拒绝重复请求（总线互斥：两臂串行，后到者重试） */
    if (s_state == MODBUS_SENSOR_WAITING) {
        return 1;
    }

    addr = (arm == 0U) ? MODBUS_SENSOR_ADDR : MODBUS_SENSOR_ADDR_ARM2;

    /* 组装 Modbus 请求帧：ADDR 03 00 01 00 01 [CRC_L] [CRC_H] */
    uint8_t tx_buf[MODBUS_REQUEST_LEN];
    tx_buf[0] = addr;                           /* 从机地址（按臂） */
    tx_buf[1] = MODBUS_FUNC_READ_HOLDING;       /* 功能码03 */
    tx_buf[2] = (uint8_t)(MODBUS_SENSOR_REG_START >> 8);   /* 寄存器高字节 */
    tx_buf[3] = (uint8_t)(MODBUS_SENSOR_REG_START & 0xFF); /* 寄存器低字节 */
    tx_buf[4] = (uint8_t)(MODBUS_SENSOR_REG_COUNT >> 8);   /* 数量高字节 */
    tx_buf[5] = (uint8_t)(MODBUS_SENSOR_REG_COUNT & 0xFF);  /* 数量低字节 */

    /* 计算CRC并附加（小端序：低字节在前） */
    uint16_t crc = Modbus_CRC16(tx_buf, 6);
    tx_buf[6] = (uint8_t)(crc & 0xFF);          /* CRC低字节 */
    tx_buf[7] = (uint8_t)(crc >> 8);            /* CRC高字节 */

    /* 清场并武装单字节中断接收（必须先于发送，避免漏收响应首字节） */
    (void)HAL_UART_AbortReceive(MODBUS_SENSOR_UART);
    s_rx_cnt = 0;
    if (HAL_UART_Receive_IT(MODBUS_SENSOR_UART, &s_rx_byte, 1U) != HAL_OK) {
        return 1;   /* 武装失败：保持原状态，调用方可走重试路径 */
    }

    /* 记录当前臂/地址，供 ISR 校验归属；先置 WAITING 再发送 */
    s_active_arm  = arm;
    s_active_addr = addr;
    s_request_tick = HAL_GetTick();
    s_state = MODBUS_SENSOR_WAITING;

    /* 轮询阻塞发送（8字节约0.7ms，调用点均在电机静止等待段，不影响生产节拍） */
    if (HAL_UART_Transmit(MODBUS_SENSOR_UART, tx_buf, MODBUS_REQUEST_LEN, 100U) != HAL_OK) {
        s_state = MODBUS_SENSOR_IDLE;
        s_active_arm = 0xFFU;
        return 1;
    }

    return 0;
}

/**
  * @brief  轮询传感器响应（非阻塞）
  * @note   接收与校验已在中断回调里完成，这里只做状态推进与超时判定。
  *         本函数是**全局**的（两个实例都会调，超时判定只生效一次）；
  *         调用方判结果必须用 GetStateFor(arm)，不要直接用本函数返回值
  *         或全局 GetState()，否则会读到另一臂的 DONE。
  * @retval 1=数据已就绪, 0=仍在等待或出错（仅诊断语义，不参与按臂判定）
  */
uint8_t Modbus_Sensor_Poll(void)
{
    if (s_state == MODBUS_SENSOR_WAITING) {
        /* 超时检查 */
        if ((HAL_GetTick() - s_request_tick) >= MODBUS_SENSOR_TIMEOUT_MS) {
            s_state = MODBUS_SENSOR_TIMEOUT;
        }
        return 0;
    }

    return (s_state == MODBUS_SENSOR_DONE) ? 1 : 0;
}

/**
  * @brief  UART 接收完成回调（覆盖 HAL 弱回调，仅处理 Modbus 传感器所在的 USART3）
  * @note   每字节到达即触发：连续收满 7 字节做帧头/CRC 校验，通过则更新距离并置 DONE。
  *         只在 WAITING 状态下收帧，空闲期字节视为噪声丢弃。
  *         本函数在中断上下文执行，不调用任何 RTOS API。
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3) {
        return;
    }

    if (s_state == MODBUS_SENSOR_WAITING) {
        s_rx_buf[s_rx_cnt] = s_rx_byte;
        s_rx_cnt++;

        /* 接收满7字节，校验 */
        if (s_rx_cnt >= MODBUS_RESPONSE_LEN) {
            s_rx_cnt = 0;

            /* 校验帧头（按当前请求的从机地址）/功能码/字节数 */
            if (s_rx_buf[0] == s_active_addr &&
                s_rx_buf[1] == MODBUS_FUNC_READ_HOLDING &&
                s_rx_buf[2] == 0x02U) {

                /* CRC校验：前5字节计算，与接收的末2字节比较 */
                uint16_t crc_calc = Modbus_CRC16((uint8_t *)s_rx_buf, 5U);
                uint16_t crc_recv = (uint16_t)s_rx_buf[5] | ((uint16_t)s_rx_buf[6] << 8);

                if (crc_calc == crc_recv) {
                    /* CRC通过，提取距离值（大端序：高字节在前），写入当前臂缓存 */
                    uint8_t arm = (s_active_arm < MODBUS_SENSOR_ARM_COUNT) ? s_active_arm : 0U;
                    s_distance_mm[arm] = ((uint16_t)s_rx_buf[3] << 8) | s_rx_buf[4];
                    s_state = MODBUS_SENSOR_DONE;
                } else {
                    /* CRC错误 */
                    s_state = MODBUS_SENSOR_CRC_ERROR;
                }
            }
            /* 帧头不匹配：丢弃本帧，下一次 StartRead 重新同步 */
        }
    } else {
        /* 非等待期收到字节：丢弃，防止噪声错位进下一帧 */
        s_rx_cnt = 0;
    }

    /* 重新武装下一字节接收 */
    (void)HAL_UART_Receive_IT(MODBUS_SENSOR_UART, &s_rx_byte, 1U);
}

/**
  * @brief  获取最近一次读取的距离值
  * @param  arm: 臂号（0=臂1，1=臂2）
  */
uint16_t Modbus_Sensor_GetDistance(uint8_t arm)
{
    if (arm >= MODBUS_SENSOR_ARM_COUNT) {
        return 0U;
    }
    return s_distance_mm[arm];
}

/**
  * @brief  获取当前传感器状态（全局，不带臂归属；仅供诊断）
  */
ModbusSensorState_t Modbus_Sensor_GetState(void)
{
    return s_state;
}

/**
  * @brief  按臂查询本次读取状态（带归属校验）
  * @note   s_state 是全局单例，但一次请求只属于一个臂。若当前 s_active_arm
  *         不是调用方，说明总线正被另一臂占用（或空闲），此时对本臂而言
  *         应表现为"还没发起"，一律返回 IDLE。
  *         这样即便两个实例在同一 tick 都进入轮询态，也只有发起者能看到
  *         DONE / TIMEOUT，杜绝"拿本臂旧缓存当本次读数"。
  */
ModbusSensorState_t Modbus_Sensor_GetStateFor(uint8_t arm)
{
    if (arm >= MODBUS_SENSOR_ARM_COUNT) {
        return MODBUS_SENSOR_IDLE;
    }
    if (s_active_arm != arm) {
        return MODBUS_SENSOR_IDLE;
    }
    return (ModbusSensorState_t)s_state;
}

/**
  * @brief  消费本臂的一次终态，释放总线给另一臂
  * @note   只清 DONE / TIMEOUT / CRC_ERROR；WAITING 是进行中的请求，
  *         绝不能在这里打断（ISR 仍会写 DONE、写距离缓存）。
  *         不清 s_distance_mm：调用方可能已在消费前/后读取该值。
  *         顺序：先判归属，再清状态，最后释放 s_active_arm；
  *         ISR 只在 WAITING 分支访问这些量，终态下不会并发写。
  */
void Modbus_Sensor_Consume(uint8_t arm)
{
    if (arm >= MODBUS_SENSOR_ARM_COUNT) {
        return;
    }
    if (s_active_arm != arm) {
        return;   /* 不是本臂的结果，不动 */
    }
    if (s_state == MODBUS_SENSOR_DONE ||
        s_state == MODBUS_SENSOR_TIMEOUT ||
        s_state == MODBUS_SENSOR_CRC_ERROR) {
        s_state = MODBUS_SENSOR_IDLE;
        s_active_arm = 0xFFU;
    }
}
