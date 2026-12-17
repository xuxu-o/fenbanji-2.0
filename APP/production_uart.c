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
#include "xl9555_output.h"
#include "cmsis_os2.h"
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

    if (cmd == (CMD_DIRECTION_TRACE | 0x80U)) {
        /* Telemetry must never overwrite a queued heartbeat, command reply or fault. */
        return uart_ring_try_write(huart, frame_buf, frame_len, 128U);
    }
    return uart_ring_write(huart, frame_buf, frame_len);
}

void Production_UART_ServiceDirectionTrace(UART_HandleTypeDef *huart) {
    static uint32_t last_send_tick;
    XL9555_TraceBatch_t batch;
    uint32_t now = osKernelGetTickCount();
    uint16_t payload_len;
    if ((now - last_send_tick) < 10U) {
        return;
    }
    last_send_tick = now;
    if (XL9555_TracePeek(&batch, XL9555_TRACE_REPORT_RECORDS) == 0U) {
        return;
    }
    batch.message_type = 1U;
    payload_len = (uint16_t)(24U + batch.count * sizeof(XL9555_TraceRecord_t));
    if (Production_UART_SendFrame(huart, DEVICE_ADDRESS,
            (uint16_t)batch.records[batch.count - 1U].event_id,
            CMD_DIRECTION_TRACE | 0x80U, (const uint8_t *)&batch, payload_len) == HAL_OK) {
        XL9555_TraceCommit(&batch); /* retire only after the whole frame entered the TX queue */
    } else {
        XL9555_TraceDeferred(); /* retain events; retry later without blocking control */
    }
}

/* ============================================================================
 *  命令应答  cmd_reply = original_cmd | 0x80
 * ============================================================================ */

HAL_StatusTypeDef Production_UART_SendACK(
    UART_HandleTypeDef* huart,
    uint8_t  address,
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
        address,
        sequence,
        original_cmd | 0x80,
        ack_payload,
        2
    );
}

HAL_StatusTypeDef Production_UART_SendHeartbeatAll(UART_HandleTypeDef *huart,
                                                  const UartFrame_t *request,
                                                  const HeartbeatArmSnapshot_t *arms,
                                                  uint8_t arm_count) {
    uint8_t payload[UART_HEARTBEAT_ALL_PAYLOAD_LEN] = {0};
    if (huart == NULL || request == NULL || arms == NULL ||
        request->cmd != CMD_HEARTBEAT_ALL || request->address != DEVICE_ADDRESS) {
        return HAL_ERROR; /* Only the controller entry address responds. */
    }
    if (request->version != PROTOCOL_VERSION || request->payload_len != 0U) {
        return Production_UART_SendACK(huart, DEVICE_ADDRESS, CMD_HEARTBEAT_ALL,
            request->sequence, ACK_RESULT_INVALID_PARAM, ACK_STAGE_COMPLETED);
    }
    if (arm_count != UART_HEARTBEAT_ALL_ARM_COUNT) {
        return Production_UART_SendACK(huart, DEVICE_ADDRESS, CMD_HEARTBEAT_ALL,
            request->sequence, ACK_RESULT_INVALID_STATE, ACK_STAGE_COMPLETED);
    }
    payload[1] = arm_count;
    for (uint8_t arm = 0U; arm < arm_count; arm++) {
        uint8_t offset = (uint8_t)(2U + 6U * arm);
        uint16_t alarm = arms[arm].sys_state == SYS_STATE_ERROR ? arms[arm].last_error : 0U;
        payload[offset] = arms[arm].address;
        payload[offset + 1U] = Production_UART_MapSystemState(arms[arm].sys_state);
        payload[offset + 2U] = arms[arm].homed;
        payload[offset + 3U] = arms[arm].sys_state == SYS_STATE_ESTOP ? 1U : 0U;
        payload[offset + 4U] = (uint8_t)alarm;
        payload[offset + 5U] = (uint8_t)(alarm >> 8);
    }
#if UART_RING_DIAG_ENABLE
    uart_ring_diag_heartbeat(DEVICE_ADDRESS, request->sequence, CMD_HEARTBEAT_ALL);
#endif
    return Production_UART_SendFrame(huart, DEVICE_ADDRESS, request->sequence,
        CMD_HEARTBEAT_ALL | 0x80, payload, sizeof(payload));
}

#if UART_RING_DIAG_ENABLE
HAL_StatusTypeDef Production_UART_SendDiagTrace(UART_HandleTypeDef *huart,
                                               uint8_t address,
                                               const UartFrame_t *request) {
    uart_diag_trace_page_t page;
    uint32_t after_id;
    uint32_t end_id;
    uint16_t length;
    if (request == NULL) {
        return HAL_ERROR;
    }
    if (request->payload_len != 8U) {
        return Production_UART_SendACK(huart, address, CMD_QUERY_DIAG_TRACE,
            request->sequence, ACK_RESULT_INVALID_PARAM, ACK_STAGE_COMPLETED);
    }
    memcpy(&after_id, &request->payload[0], sizeof(after_id));
    memcpy(&end_id, &request->payload[4], sizeof(end_id));
    length = uart_ring_get_trace(after_id, end_id, &page);
    return Production_UART_SendFrame(huart, address, request->sequence,
        CMD_QUERY_DIAG_TRACE | 0x80, (const uint8_t *)&page, length);
}
#endif

/* ============================================================================
 *  设备状态上报 (0xF0 主动推送)
 * ============================================================================ */

/**
  * @brief  由设备地址反推臂号（四代机双臂：0x01=臂1，0x02=臂2）
  * @note   状态帧里的 x/y/z 必须报本臂的真实坐标，不能固定读 X1/Y1/Z1。
  */
static uint8_t Production_UART_ArmFromAddress(uint8_t address) {
    uint8_t arm = (uint8_t)(address - DEVICE_ADDRESS);

    return (arm < (uint8_t)ARM_COUNT) ? arm : 0U;
}

HAL_StatusTypeDef Production_UART_SendStatus(
    UART_HandleTypeDef* huart,
    uint8_t  address,
    uint8_t state_code,
    uint8_t  homed,
    uint8_t  emergency,
    uint16_t alarm_code
) {
    FullStatusPayload_t pkt;
    uint8_t arm = Production_UART_ArmFromAddress(address);

    memset(&pkt, 0, sizeof(pkt));
    pkt.result_code = 0x00;
    pkt.state_code  = state_code;
    pkt.homed       = homed;
    pkt.emergency   = emergency;
    pkt.alarm_code  = alarm_code;

    /* 读取该臂电机实际位置 (mm → μm) */
    {
        float x_mm = 0.0f, y_mm = 0.0f, z_mm = 0.0f;
        Production_Motor_GetPosition(AxisOf(arm, MOTOR_AXIS_X1), &x_mm);
        Production_Motor_GetPosition(AxisOf(arm, MOTOR_AXIS_Y1), &y_mm);
        Production_Motor_GetPosition(AxisOf(arm, MOTOR_AXIS_Z1), &z_mm);
        pkt.x_um = (int32_t)(x_mm * 1000.0f);
        pkt.y_um = (int32_t)(y_mm * 1000.0f);
        pkt.z_um = (int32_t)(z_mm * 1000.0f);
    }

    return Production_UART_SendFrame(
        huart,
        address,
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
    uint8_t  address,
    uint8_t  sys_state,
    uint8_t  homed,
    uint16_t alarm_code
) {
    uint8_t state_code = Production_UART_MapSystemState(sys_state);
    uint8_t emergency  = (sys_state == SYS_STATE_ESTOP) ? 1 : 0;
    return Production_UART_SendStatus(huart, address, state_code, homed, emergency, alarm_code);
}
