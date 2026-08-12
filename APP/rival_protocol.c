/**
  ******************************************************************************
  * @file           : rival_protocol.c
  * @brief          : 下位机通信协议实现（CRC算法 + 8状态接收状态机 + 发送函数）
  ******************************************************************************
  * @attention
  *
  * 本模块实现了下位机通信协议的核心逻辑：
  * 1. CRC-16/MODBUS校验算法（查表法优化）
  * 2. 8状态接收状态机（逐字节解析，自动错误恢复）
  * 3. 0x76/0x78命令发送（DMA非阻塞发送）
  *
  * 设计模式：
  * - 完全复用production_uart.c的8状态解析模式
  * - CRC算法移植自下位机代码（确保一致性）
  * - 发送使用uart_ring_write（DMA非阻塞，与其他模块一致）
  *
  ******************************************************************************
  */

#include "rival_protocol.h"
#include "uart_ring.h"
#include <string.h>

/* Private constants ---------------------------------------------------------*/

/**
  * @brief  CRC-16/MODBUS查表（256项完整表）
  * @note   多项式：0xA001（反向多项式）
  * @note   初值：0xFFFF
  * @note   移植自下位机代码，确保CRC计算一致性
  */
static const uint16_t crc16_table[256] = {
    0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
    0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
    0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
    0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
    0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
    0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
    0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
    0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
    0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
    0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
    0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
    0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
    0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
    0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
    0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
    0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
    0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
    0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
    0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
    0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
    0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
    0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
    0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
    0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
    0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
    0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
    0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
    0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
    0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
    0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
    0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
    0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040
};

/* Private function prototypes -----------------------------------------------*/
/* 无需私有函数声明，所有函数均为公开接口 */

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化接收器
  * @param  receiver: 接收器结构体指针
  * @retval 无
  */
void RivalProtocol_Init(RivalReceiver_t* receiver) {
    if (!receiver) return;

    /* 重置状态机到初始状态。
     * rival_protocol 和 production_uart 一样，都是“无包边界中断”的逐字节流解析。 */
    receiver->state = RIVAL_STATE_WAIT_HEADER1;
    receiver->data_index = 0;

    /* 清空帧缓冲 */
    memset(&receiver->frame, 0, sizeof(RivalFrame_t));
}

/**
  * @brief  计算CRC-16/MODBUS校验码
  * @param  data: 数据指针
  * @param  length: 数据长度
  * @retval CRC16值
  */
uint16_t RivalProtocol_CalculateCRC(uint8_t* data, uint16_t length) {
    uint16_t crc = 0xFFFF;  /* CRC初值 */

    for (uint16_t i = 0; i < length; i++) {
        /* 查表法：crc = (crc >> 8) ^ table[(crc ^ data[i]) & 0xFF] */
        crc = (crc >> 8) ^ crc16_table[(crc ^ data[i]) & 0xFF];
    }

    return crc;
}

/**
  * @brief  发送0x76电机移动指令
  * @param  huart: UART句柄
  * @param  motor_id: 电机ID (1-8)
  * @param  distance_mm: 移动距离（mm）
  * @retval HAL_StatusTypeDef
  * @note   当前业务里 distance_mm 是区域补偿距离，不是开放式轨迹控制接口。
  */
HAL_StatusTypeDef RivalProtocol_SendMoveCommand(
    UART_HandleTypeDef* huart,
    uint8_t motor_id,
    uint16_t distance_mm
) {
    uint8_t frame_buf[10];  /* 固定帧长：2帧头+1命令+2长度+3数据+2CRC=10字节 */
    uint16_t idx = 0;

    /* ========== 1. 帧头 ========== */
    frame_buf[idx++] = 0xAA;
    frame_buf[idx++] = 0x55;

    /* ========== 2. 命令码 ========== */
    frame_buf[idx++] = 0x76;

    /* ========== 3. 数据长度（小端序，3字节） ========== */
    frame_buf[idx++] = 0x03;  /* 长度低字节 */
    frame_buf[idx++] = 0x00;  /* 长度高字节 */

    /* ========== 4. 数据区（3字节） ========== */
    frame_buf[idx++] = motor_id;                          /* motor_id */
    frame_buf[idx++] = (uint8_t)(distance_mm & 0xFF);         /* 距离低字节 */
    frame_buf[idx++] = (uint8_t)((distance_mm >> 8) & 0xFF);  /* 距离高字节 */

    /* ========== 5. 计算CRC ========== */
    /* CRC校验范围：帧头+命令+长度+数据（不包括CRC本身） */
    uint16_t crc = RivalProtocol_CalculateCRC(frame_buf, idx);

    /* ========== 6. CRC（小端序） ========== */
    frame_buf[idx++] = (uint8_t)(crc & 0xFF);        /* CRC低字节 */
    frame_buf[idx++] = (uint8_t)((crc >> 8) & 0xFF); /* CRC高字节 */

    /* ========== 7. 通过DMA非阻塞发送 ========== */
    /* 使用uart_ring_write DMA发送（与其他模块保持一致） */
    return uart_ring_write(huart, frame_buf, idx);
}

/**
  * @brief  发送0x7C区域升降手动校准命令
  */
HAL_StatusTypeDef RivalProtocol_SendManualZoneAdjust(
    UART_HandleTypeDef* huart,
    uint8_t zone_id,
    uint8_t direction,
    float distance_mm
) {
    uint8_t frame_buf[13];  /* 2帧头+1命令+2长度+6数据+2CRC=13字节 */
    uint16_t idx = 0;

    frame_buf[idx++] = 0xAA;
    frame_buf[idx++] = 0x55;

    frame_buf[idx++] = RIVAL_CMD_MANUAL_ZONE_ADJUST;

    frame_buf[idx++] = 0x06;  /* 长度低字节 */
    frame_buf[idx++] = 0x00;  /* 长度高字节 */

    frame_buf[idx++] = zone_id;
    frame_buf[idx++] = direction;
    memcpy(&frame_buf[idx], &distance_mm, sizeof(distance_mm));
    idx += sizeof(distance_mm);

    {
        uint16_t crc = RivalProtocol_CalculateCRC(frame_buf, idx);
        frame_buf[idx++] = (uint8_t)(crc & 0xFF);
        frame_buf[idx++] = (uint8_t)((crc >> 8) & 0xFF);
    }

    return uart_ring_write(huart, frame_buf, idx);
}

/**
  * @brief  接收状态机（逐字节处理）
  * @param  receiver: 接收器结构体指针
  * @param  byte: 接收到的字节
  * @retval 1=完整帧接收完成且CRC校验通过，0=帧未完成或CRC错误
  * @note   这里仍然只做“组帧 + CRC”，具体 0x77 触发后怎样暂停/回零，交给外层状态机链路处理。
  */
uint8_t RivalProtocol_ReceiveByte(RivalReceiver_t* receiver, uint8_t byte) {
    uint8_t frame_complete = 0;  /* 返回值：是否接收到完整有效帧 */

    switch (receiver->state) {
        /* ========== 状态1：等待帧头1 (0xAA) ========== */
        case RIVAL_STATE_WAIT_HEADER1:
            if (byte == 0xAA) {
                receiver->frame.header[0] = byte;
                receiver->state = RIVAL_STATE_WAIT_HEADER2;
            }
            /* 否则保持当前状态，继续等待 */
            break;

        /* ========== 状态2：等待帧头2 (0x55) ========== */
        case RIVAL_STATE_WAIT_HEADER2:
            if (byte == 0x55) {
                receiver->frame.header[1] = byte;
                receiver->state = RIVAL_STATE_WAIT_CMD;
            } else {
                /* 错误恢复：Header2不匹配，重置状态机 */
                receiver->state = RIVAL_STATE_WAIT_HEADER1;
            }
            break;

        /* ========== 状态3：接收命令码 ========== */
        case RIVAL_STATE_WAIT_CMD:
            receiver->frame.cmd = byte;
            receiver->state = RIVAL_STATE_WAIT_LENGTH_L;
            break;

        /* ========== 状态4：接收数据长度低字节 ========== */
        case RIVAL_STATE_WAIT_LENGTH_L:
            receiver->frame.length = byte;  /* 先保存低字节 */
            receiver->state = RIVAL_STATE_WAIT_LENGTH_H;
            break;

        /* ========== 状态5：接收数据长度高字节 ========== */
        case RIVAL_STATE_WAIT_LENGTH_H:
            receiver->frame.length |= ((uint16_t)byte << 8);  /* 合并高字节（小端序） */
            receiver->data_index = 0;  /* 重置数据索引 */

            /* 长度有效性检查 */
            if (receiver->frame.length > RIVAL_MAX_DATA_LEN) {
                /* 长度超限，重置状态机（防御性编程） */
                receiver->state = RIVAL_STATE_WAIT_HEADER1;
            } else if (receiver->frame.length > 0) {
                /* 有数据区，进入数据接收状态 */
                receiver->state = RIVAL_STATE_WAIT_DATA;
            } else {
                /* 无数据区，直接进入CRC接收状态 */
                receiver->state = RIVAL_STATE_WAIT_CRC_L;
            }
            break;

        /* ========== 状态6：接收数据区 ========== */
        case RIVAL_STATE_WAIT_DATA:
            receiver->frame.data[receiver->data_index++] = byte;
            if (receiver->data_index >= receiver->frame.length) {
                /* 数据区接收完成，进入CRC接收状态 */
                receiver->state = RIVAL_STATE_WAIT_CRC_L;
            }
            break;

        /* ========== 状态7：接收CRC低字节 ========== */
        case RIVAL_STATE_WAIT_CRC_L:
            receiver->frame.crc = byte;  /* 先保存低字节 */
            receiver->state = RIVAL_STATE_WAIT_CRC_H;
            break;

        /* ========== 状态8：接收CRC高字节并校验 ========== */
        case RIVAL_STATE_WAIT_CRC_H:
        {
            receiver->frame.crc |= ((uint16_t)byte << 8);  /* 合并高字节（小端序） */

            /* ========== CRC校验 ========== */
            /* 1. 构建待校验数据：帧头+命令+长度+数据区 */
            uint8_t frame_buf[32];  /* 临时缓冲区（最大2+1+2+16=21字节） */
            uint16_t frame_len = 0;

            frame_buf[frame_len++] = receiver->frame.header[0];  /* 0xAA */
            frame_buf[frame_len++] = receiver->frame.header[1];  /* 0x55 */
            frame_buf[frame_len++] = receiver->frame.cmd;
            frame_buf[frame_len++] = (uint8_t)(receiver->frame.length & 0xFF);         /* 长度低字节 */
            frame_buf[frame_len++] = (uint8_t)((receiver->frame.length >> 8) & 0xFF);  /* 长度高字节 */

            if (receiver->frame.length > 0) {
                memcpy(&frame_buf[frame_len], receiver->frame.data, receiver->frame.length);
                frame_len += receiver->frame.length;
            }

            /* 2. 计算CRC */
            uint16_t calculated_crc = RivalProtocol_CalculateCRC(frame_buf, frame_len);

            /* 3. 对比CRC */
            if (calculated_crc == receiver->frame.crc) {
                frame_complete = 1;  /* CRC校验通过，返回完整帧标志 */
            }
            /* CRC校验失败：丢弃帧，不上报错误（自动恢复）。
             * 这条侧链协议只做轻量联动，不在帧层叠复杂重试。 */

            /* 4. 重置状态机，准备接收下一帧 */
            receiver->state = RIVAL_STATE_WAIT_HEADER1;
            break;
        }

        /* ========== 默认：未知状态（防御性编程） ========== */
        default:
            receiver->state = RIVAL_STATE_WAIT_HEADER1;
            break;
    }

    return frame_complete;
}

/**
  * @brief  发送0x78回零完成确认
  * @note   这不是给上位机的 ACK，而是给第二下位机回一声：
  *         “你刚才报的那一路满框/触发，我这边已经完成回零收口了。”
  */
HAL_StatusTypeDef RivalProtocol_SendHomingComplete(
    UART_HandleTypeDef* huart,
    uint8_t motor_id
) {
    uint8_t frame_buf[8];  /* 固定帧长：8字节 */
    uint16_t idx = 0;

    /* 帧头 */
    frame_buf[idx++] = 0xAA;
    frame_buf[idx++] = 0x55;

    /* 命令码 */
    frame_buf[idx++] = 0x78;

    /* 数据长度（小端序，1字节） */
    frame_buf[idx++] = 0x01;  /* 长度低字节 */
    frame_buf[idx++] = 0x00;  /* 长度高字节 */

    /* 数据区（1字节） */
    frame_buf[idx++] = motor_id;

    /* 计算CRC（校验范围：帧头+命令+长度+数据） */
    uint16_t crc = RivalProtocol_CalculateCRC(frame_buf, idx);

    /* CRC（小端序） */
    frame_buf[idx++] = (uint8_t)(crc & 0xFF);        /* CRC低字节 */
    frame_buf[idx++] = (uint8_t)((crc >> 8) & 0xFF); /* CRC高字节 */

    /* DMA非阻塞发送 */
    return uart_ring_write(huart, frame_buf, idx);
}

/**
  * @brief  发送0x79清除报警信号（无数据段）
  */
HAL_StatusTypeDef RivalProtocol_SendClearAlarm(UART_HandleTypeDef* huart) {
    uint8_t frame_buf[7];  /* 无数据段：2帧头+1命令+2长度+2CRC=7字节 */
    uint16_t idx = 0;

    /* 帧头 */
    frame_buf[idx++] = 0xAA;
    frame_buf[idx++] = 0x55;

    /* 命令码 */
    frame_buf[idx++] = 0x79;

    /* 数据长度（小端序，0字节） */
    frame_buf[idx++] = 0x00;  /* 长度低字节 */
    frame_buf[idx++] = 0x00;  /* 长度高字节 */

    /* 计算CRC（校验范围：帧头+命令+长度） */
    uint16_t crc = RivalProtocol_CalculateCRC(frame_buf, idx);

    /* CRC（小端序） */
    frame_buf[idx++] = (uint8_t)(crc & 0xFF);        /* CRC低字节 */
    frame_buf[idx++] = (uint8_t)((crc >> 8) & 0xFF);  /* CRC高字节 */

    /* DMA非阻塞发送 */
    return uart_ring_write(huart, frame_buf, idx);
}

HAL_StatusTypeDef RivalProtocol_SendAbortDeferred(UART_HandleTypeDef* huart) {
    uint8_t frame_buf[7];
    uint16_t idx = 0;

    frame_buf[idx++] = 0xAA;
    frame_buf[idx++] = 0x55;
    frame_buf[idx++] = RIVAL_CMD_ABORT_DEFERRED;
    frame_buf[idx++] = 0x00;
    frame_buf[idx++] = 0x00;

    {
        uint16_t crc = RivalProtocol_CalculateCRC(frame_buf, idx);
        frame_buf[idx++] = (uint8_t)(crc & 0xFF);
        frame_buf[idx++] = (uint8_t)((crc >> 8) & 0xFF);
    }

    return uart_ring_write(huart, frame_buf, idx);
}
