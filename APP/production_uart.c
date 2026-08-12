/**
  ******************************************************************************
  * @file           : production_uart.c
  * @brief          : 分拣系统串口通信协议实现 — 适配 Python 上位机 V2
  ******************************************************************************
  *
  *  帧格式：AA 55 | ver(1) | addr(1) | seq(2) | cmd(1) | len(2) | payload(N) | CRC(2)
  *  CRC 范围：ver ~ payload（不含帧头）
  *  CRC 算法：CRC-16/MODBUS
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "production_uart.h"
#include "uart_ring.h"
#include "production_types.h"   /* SystemState_t, SYS_STATE_xxx */
#include "production_motor.h"   /* Production_Motor_GetPosition */
#include <string.h>

/* ============================================================================
 *  内部常量
 * ============================================================================ */

/** 固定帧体大小：ver(1)+addr(1)+seq(2)+cmd(1)+len(2) = 7 */
#define FIXED_BODY_SIZE     7
/** 最小帧长度：header(2) + body(7) + crc(2) = 11 */
#define MIN_FRAME_SIZE      (2 + FIXED_BODY_SIZE + 2)

/* ============================================================================
 *  Init
 * ============================================================================ */

void Production_UART_Init(UartReceiver_t* receiver) {
    receiver->state = UART_STATE_WAIT_HEADER1;
    receiver->data_index = 0;
    memset(&receiver->frame, 0, sizeof(UartFrame_t));
}

/* ============================================================================
 *  接收状态机
 * ============================================================================ */

uint8_t Production_UART_ReceiveByte(UartReceiver_t* receiver, uint8_t byte) {
    uint8_t frame_complete = 0;

    switch (receiver->state) {

        case UART_STATE_WAIT_HEADER1:
            if (byte == UART_FRAME_HEADER_1) {
                receiver->state = UART_STATE_WAIT_HEADER2;
            }
            break;

        case UART_STATE_WAIT_HEADER2:
            if (byte == UART_FRAME_HEADER_2) {
                receiver->state = UART_STATE_WAIT_VERSION;
            } else {
                receiver->state = UART_STATE_WAIT_HEADER1;
            }
            break;

        case UART_STATE_WAIT_VERSION:
            receiver->frame.version = byte;
            receiver->state = UART_STATE_WAIT_ADDRESS;
            break;

        case UART_STATE_WAIT_ADDRESS:
            receiver->frame.address = byte;
            receiver->state = UART_STATE_WAIT_SEQ_L;
            break;

        case UART_STATE_WAIT_SEQ_L:
            receiver->frame.sequence = byte;
            receiver->state = UART_STATE_WAIT_SEQ_H;
            break;

        case UART_STATE_WAIT_SEQ_H:
            receiver->frame.sequence |= ((uint16_t)byte << 8);
            receiver->state = UART_STATE_WAIT_CMD;
            break;

        case UART_STATE_WAIT_CMD:
            receiver->frame.cmd = byte;
            receiver->state = UART_STATE_WAIT_LENGTH_L;
            break;

        case UART_STATE_WAIT_LENGTH_L:
            receiver->frame.payload_len = byte;
            receiver->state = UART_STATE_WAIT_LENGTH_H;
            break;

        case UART_STATE_WAIT_LENGTH_H:
            receiver->frame.payload_len |= ((uint16_t)byte << 8);
            receiver->data_index = 0;
            if (receiver->frame.payload_len > 0) {
                receiver->state = UART_STATE_WAIT_DATA;
            } else {
                receiver->state = UART_STATE_WAIT_CRC_L;
            }
            break;

        case UART_STATE_WAIT_DATA:
            if (receiver->data_index < UART_MAX_DATA_LEN) {
                receiver->frame.payload[receiver->data_index++] = byte;
                if (receiver->data_index >= receiver->frame.payload_len) {
                    receiver->state = UART_STATE_WAIT_CRC_L;
                }
            } else {
                /* 数据超长，丢弃重来 */
                receiver->state = UART_STATE_WAIT_HEADER1;
            }
            break;

        case UART_STATE_WAIT_CRC_L:
            receiver->frame.crc = byte;
            receiver->state = UART_STATE_WAIT_CRC_H;
            break;

        case UART_STATE_WAIT_CRC_H:
        {
            receiver->frame.crc |= ((uint16_t)byte << 8);

            /*
             * CRC 校验范围：从 ver 到 payload 结束（不含帧头 AA 55）
             * 构建校验数据：ver | addr | seq_L | seq_H | cmd | len_L | len_H | payload...
             */
            uint8_t crc_buf[MIN_FRAME_SIZE + UART_MAX_DATA_LEN];
            uint16_t crc_len = 0;

            crc_buf[crc_len++] = receiver->frame.version;
            crc_buf[crc_len++] = receiver->frame.address;
            crc_buf[crc_len++] = (uint8_t)(receiver->frame.sequence & 0xFF);
            crc_buf[crc_len++] = (uint8_t)((receiver->frame.sequence >> 8) & 0xFF);
            crc_buf[crc_len++] = receiver->frame.cmd;
            crc_buf[crc_len++] = (uint8_t)(receiver->frame.payload_len & 0xFF);
            crc_buf[crc_len++] = (uint8_t)((receiver->frame.payload_len >> 8) & 0xFF);

            if (receiver->frame.payload_len > 0) {
                uint16_t copy_len = (receiver->frame.payload_len > UART_MAX_DATA_LEN)
                                    ? UART_MAX_DATA_LEN
                                    : receiver->frame.payload_len;
                memcpy(&crc_buf[crc_len], receiver->frame.payload, copy_len);
                crc_len += copy_len;
            }

            uint16_t calculated_crc = Production_UART_CalculateCRC(crc_buf, crc_len);
            if (calculated_crc == receiver->frame.crc) {
                frame_complete = 1;
            }

            receiver->state = UART_STATE_WAIT_HEADER1;
            break;
        }

        default:
            receiver->state = UART_STATE_WAIT_HEADER1;
            break;
    }

    return frame_complete;
}

/* ============================================================================
 *  CRC-16/MODBUS
 * ============================================================================ */

uint16_t Production_UART_CalculateCRC(uint8_t* data, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc = crc >> 1;
            }
        }
    }
    return crc;
}

/* ============================================================================
 *  通用发送帧
 * ============================================================================ */

HAL_StatusTypeDef Production_UART_SendFrame(
    UART_HandleTypeDef* huart,
    uint8_t  address,
    uint16_t sequence,
    uint8_t  cmd,
    const uint8_t* payload,
    uint16_t payload_len
) {
    uint8_t frame_buf[MIN_FRAME_SIZE + UART_MAX_DATA_LEN];
    uint16_t frame_len = 0;

    if (payload_len > UART_MAX_DATA_LEN) {
        return HAL_ERROR;
    }

    /* 1. 帧头 */
    frame_buf[frame_len++] = UART_FRAME_HEADER_1;
    frame_buf[frame_len++] = UART_FRAME_HEADER_2;

    /* 2. 帧体：ver | addr | seq | cmd | len */
    frame_buf[frame_len++] = PROTOCOL_VERSION;
    frame_buf[frame_len++] = address;
    frame_buf[frame_len++] = (uint8_t)(sequence & 0xFF);
    frame_buf[frame_len++] = (uint8_t)((sequence >> 8) & 0xFF);
    frame_buf[frame_len++] = cmd;
    frame_buf[frame_len++] = (uint8_t)(payload_len & 0xFF);
    frame_buf[frame_len++] = (uint8_t)((payload_len >> 8) & 0xFF);

    /* 3. payload */
    if (payload != NULL && payload_len > 0) {
        memcpy(&frame_buf[frame_len], payload, payload_len);
        frame_len += payload_len;
    }

    /* 4. CRC — 范围从 ver 开始（跳过帧头） */
    uint16_t crc = Production_UART_CalculateCRC(&frame_buf[2], frame_len - 2);

    frame_buf[frame_len++] = (uint8_t)(crc & 0xFF);
    frame_buf[frame_len++] = (uint8_t)((crc >> 8) & 0xFF);

    return uart_ring_write(huart, frame_buf, frame_len);
}

/* ============================================================================
 *  命令应答  cmd_reply = original_cmd | 0x80
 * ============================================================================ */

HAL_StatusTypeDef Production_UART_SendACK(
    UART_HandleTypeDef* huart,
    uint8_t  original_cmd,
    uint16_t sequence,
    uint8_t  result_code,
    uint8_t  stage
) {
    uint8_t ack_payload[2];
    ack_payload[0] = result_code;
    ack_payload[1] = stage;
    return Production_UART_SendFrame(
        huart,
        DEVICE_ADDRESS,
        sequence,
        original_cmd | 0x80,
        ack_payload,
        2
    );
}

/* ============================================================================
 *  设备状态上报 (0xF0 主动推送)
 * ============================================================================ */

HAL_StatusTypeDef Production_UART_SendStatus(
    UART_HandleTypeDef* huart,
    uint8_t  state_code,
    uint8_t  homed,
    uint8_t  emergency,
    uint16_t alarm_code
) {
    FullStatusPayload_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.result_code = 0x00;
    pkt.state_code  = state_code;
    pkt.homed       = homed;
    pkt.emergency   = emergency;
    pkt.alarm_code  = alarm_code;

    /* 读取电机实际位置 (mm → μm) */
    {
        float x_mm = 0.0f, y_mm = 0.0f, z_mm = 0.0f;
        Production_Motor_GetPosition(MOTOR_AXIS_X, &x_mm);
        Production_Motor_GetPosition(MOTOR_AXIS_Y, &y_mm);
        Production_Motor_GetPosition(MOTOR_AXIS_Z, &z_mm);
        pkt.x_um = (int32_t)(x_mm * 1000.0f);
        pkt.y_um = (int32_t)(y_mm * 1000.0f);
        pkt.z_um = (int32_t)(z_mm * 1000.0f);
    }

    return Production_UART_SendFrame(
        huart,
        DEVICE_ADDRESS,
        0,  /* 主动上报 seq=0 */
        CMD_UNSOLICITED_STATUS,
        (const uint8_t*)&pkt,
        sizeof(pkt)
    );
}

/* ============================================================================
 *  SystemState_t → DeviceStateCode_t 映射
 * ============================================================================ */

uint8_t Production_UART_MapSystemState(uint8_t sys_state) {
    switch (sys_state) {
        case SYS_STATE_STANDBY:  return DEVICE_STATE_STANDBY;        /* 4 */
        case SYS_STATE_RUNNING:  return DEVICE_STATE_RUNNING;        /* 5 */
        case SYS_STATE_PAUSE:    return DEVICE_STATE_PAUSED;         /* 6 */
        case SYS_STATE_HOMING:   return DEVICE_STATE_HOMING;         /* 3 */
        case SYS_STATE_ERROR:    return DEVICE_STATE_ALARM;          /* 7 */
        case SYS_STATE_ESTOP:    return DEVICE_STATE_EMERGENCY_STOP; /* 8 */
        default:                 return DEVICE_STATE_STANDBY;
    }
}

/* ============================================================================
 *  便捷函数：用 sys_state 发送状态上报
 * ============================================================================ */

HAL_StatusTypeDef Production_UART_SendSysState(
    UART_HandleTypeDef* huart,
    uint8_t  sys_state,
    uint8_t  homed,
    uint16_t alarm_code
) {
    uint8_t state_code = Production_UART_MapSystemState(sys_state);
    uint8_t emergency  = (sys_state == SYS_STATE_ESTOP) ? 1 : 0;
    return Production_UART_SendStatus(huart, state_code, homed, emergency, alarm_code);
}
