#include "uart_ring.h"
#include "production_uart.h"
#include <stdlib.h>
#include <string.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "Failed at line %d: %s\n", __LINE__, #condition); exit(1); \
} } while (0)

RCC_TypeDef test_rcc = {0x12340000U};
DMA_HandleTypeDef hdma_usart2_rx;
UART_HandleTypeDef huart2 = {0, 0, 0, &hdma_usart2_rx};
extern uint8_t uart2_rx_dma_buffer[256];
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *, uint16_t);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
static uint32_t tick, primask;
static HAL_StatusTypeDef rx_result = HAL_OK, tx_result = HAL_OK;
static uint8_t wire[4096];
static size_t wire_length;
static uint8_t tx_active;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1; }
void __set_PRIMASK(uint32_t value) { primask = value; }
void Production_Motor_GetPosition(MotorAxis_t axis, float *position) {
    (void)axis; *position = 0;
}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart,
                                             uint8_t *buffer, uint16_t length) {
    (void)buffer;
    uart->ErrorCode = 0; /* Verify that the original error is captured before this. */
    if (rx_result == HAL_OK) { uart->RxState = 1; uart->hdmarx->counter = length; }
    return rx_result;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart,
                                       uint8_t *buffer, uint16_t length) {
    (void)uart;
    if (tx_result == HAL_OK) {
        CHECK(wire_length + length <= sizeof(wire));
        memcpy(wire + wire_length, buffer, length);
        wire_length += length;
        tx_active = 1;
    }
    return tx_result;
}
static void finish_tx(void) {
    while (tx_active) {
        tx_active = 0;
        tick++;
        HAL_UART_TxCpltCallback(&huart2);
    }
}
#if UART_RING_DIAG_ENABLE
static uint32_t current_end(void) {
    uart_diag_trace_page_t page;
    uart_ring_get_trace(0, 0, &page);
    return page.end_id;
}
static uart_diag_event_t find_event(uint32_t after, uint16_t type) {
    uart_diag_trace_page_t page;
    uint32_t end = current_end();
    do {
        uart_ring_get_trace(after, end, &page);
        for (uint8_t i = 0; i < page.count; i++) {
            if (page.events[i].type == type) { return page.events[i]; }
        }
        after = page.next_after;
    } while (page.count && after < end);
    fprintf(stderr, "Missing event type %u\n", type); exit(1);
}
#endif

static UartFrame_t decode_wire(void) {
    UartReceiver_t receiver;
    uint8_t frames = 0U;
    Production_UART_Init(&receiver);
    for (size_t i = 0U; i < wire_length; i++) {
        frames += Production_UART_ReceiveByte(&receiver, wire[i]);
    }
    CHECK(frames == 1U); /* One request must not produce one response per arm. */
    return receiver.frame;
}

int main(void) {
#if UART_RING_DIAG_ENABLE
    uart_diag_trace_page_t page;
    uart_ring_diag_t diag;
    uart_diag_event_t event;
    uint32_t before, end;
    CHECK(sizeof(diag) == 36 && sizeof(event) == 48 && sizeof(page) == 128);
    CHECK(uart_ring_get_trace(0, 0, NULL) == 0);
    CHECK(uart_ring_get_diag(NULL) == HAL_ERROR);
    CHECK(uart_ring_get_trace(0, 0, &page) == 32 && page.count == 0);
    CHECK(primask == 0);

    /* Initialization is retained even though the RX ring initializes later. */
    tick = 10;
    CHECK(uart_ring_start_rx(&huart2, uart2_rx_dma_buffer, 256,
                             UART_DIAG_SOURCE_INIT) == HAL_OK);
    uart_ring_init();
    uart_ring_get_trace(0, 0, &page);
    CHECK(page.reset_flags == test_rcc.RSR && page.events[0].source == UART_DIAG_SOURCE_INIT);
    before = current_end();
    tick = 100;
    uart_ring_diag_task_progress();
    uart_ring_diag_sample();
    CHECK(current_end() == before + 2);
    tick = 999;
    uart_ring_diag_sample();
    CHECK(current_end() == before + 2);
    tick = 1100;
    uart_ring_diag_sample();
    CHECK(current_end() == before + 4);

    /* Error flags survive the HAL restart clearing ErrorCode; BUSY is not success. */
    before = current_end();
    tick = 1200;
    huart2.ErrorCode = HAL_UART_ERROR_FE | HAL_UART_ERROR_NE;
    rx_result = HAL_BUSY;
    HAL_UART_ErrorCallback(&huart2);
    uart_ring_get_diag(&diag);
    CHECK(diag.err_cb_total == 1 && diag.err_fe == 1 && diag.err_ne == 1);
    CHECK(diag.rx_restart_cnt == 1 && diag.last_err_code == 6 && diag.last_err_tick == tick);
    event = find_event(before, UART_DIAG_ERROR);
    CHECK(event.data[0] == 6 && event.tick == tick);
    event = find_event(before, UART_DIAG_RX_START);
    CHECK(event.source == UART_DIAG_SOURCE_ERROR && event.data[1] == HAL_BUSY);
    CHECK(event.data[8] == 0);
    rx_result = HAL_OK;
    memset(uart2_rx_dma_buffer, 0x42, sizeof(uart2_rx_dma_buffer));
    HAL_UARTEx_RxEventCallback(&huart2, 300); /* Existing clamp is still effective. */
    CHECK(uart_ring_rx_available(&huart2) == 256);
    CHECK(find_event(before, UART_DIAG_RX_RESUMED).data[0] == 256);
    event = find_event(event.id, UART_DIAG_RX_START);
    CHECK(event.source == UART_DIAG_SOURCE_RX_EVENT && event.data[1] == HAL_OK);
    before = current_end();
    rx_result = HAL_ERROR;
    HAL_UARTEx_RxEventCallback(&huart2, 1);
    event = find_event(before, UART_DIAG_RX_START);
    CHECK(event.source == UART_DIAG_SOURCE_RX_EVENT && event.data[1] == HAL_ERROR);
    rx_result = HAL_OK;

    /* Heartbeat queue byte ranges match the actual DMA completion range. */
    before = current_end();
    uart_ring_diag_heartbeat(2, 0x1234, CMD_HEARTBEAT);
    {
        uint32_t previous = current_end();
        uart_ring_start_rx(&huart2, uart2_rx_dma_buffer, 256, UART_DIAG_SOURCE_RX_EVENT);
        CHECK(current_end() == previous); /* Quiet normal RX does not flood history. */
    }
    {
        uint8_t heartbeat[6] = {0};
        CHECK(Production_UART_SendFrame(&huart2, 2, 0x1234, 0x82, heartbeat, 6) == HAL_OK);
    }
    finish_tx();
    event = find_event(before, UART_DIAG_HEARTBEAT_QUEUED);
    CHECK(event.data[0] == 0x00021234 && event.data[2] - event.data[1] == 17);
    {
        uart_diag_event_t completed = find_event(before, UART_DIAG_TX_COMPLETE);
        CHECK(completed.data[0] == event.data[1] && completed.data[1] == event.data[2]);
        CHECK(completed.data[2] == event.data[3]);
    }
#else
    uart_ring_init();
#endif

    /* Combined heartbeat: actual formatter, CRC and TX trace; arm states differ. */
    {
        UartFrame_t request = {0};
        UartFrame_t response;
        HeartbeatArmSnapshot_t arms[2] = {
            {1, SYS_STATE_STANDBY, 1, 0xDEAD},
            {2, SYS_STATE_RUNNING, 0, 0xBEEF}
        };
        request.version = PROTOCOL_VERSION;
        request.address = DEVICE_ADDRESS;
        request.cmd = CMD_HEARTBEAT_ALL;
        request.sequence = 0xCAFE;
        wire_length = 0U;
#if UART_RING_DIAG_ENABLE
        before = current_end();
#endif
        CHECK(Production_UART_SendHeartbeatAll(&huart2, &request, arms, 2) == HAL_OK);
        finish_tx();
        CHECK(wire_length == 25U);
        response = decode_wire();
        CHECK(response.cmd == 0x83U && response.address == DEVICE_ADDRESS);
        CHECK(response.sequence == request.sequence && response.payload_len == 14U);
        {
            const uint8_t expected[14] = {0, 2, 1, DEVICE_STATE_STANDBY, 1, 0, 0, 0,
                                         2, DEVICE_STATE_RUNNING, 0, 0, 0, 0};
            CHECK(memcmp(response.payload, expected, sizeof(expected)) == 0);
        }
#if UART_RING_DIAG_ENABLE
        event = find_event(before, UART_DIAG_HEARTBEAT_RX);
        CHECK(event.data[0] == 0x0001CAFE && event.data[3] == CMD_HEARTBEAT_ALL);
        event = find_event(before, UART_DIAG_HEARTBEAT_QUEUED);
        CHECK(event.data[2] - event.data[1] == 25U && event.data[4] == CMD_HEARTBEAT_ALL);
        {
            uart_diag_event_t completed = find_event(before, UART_DIAG_TX_COMPLETE);
            CHECK(completed.data[0] == event.data[1] && completed.data[1] == event.data[2]);
            CHECK(completed.data[2] == event.data[3]);
        }
#endif
        /* Current fault belongs to arm2; stale arm1 fault must remain clear. */
        arms[1].sys_state = SYS_STATE_ERROR;
        arms[1].last_error = 0x1234;
        wire_length = 0U;
        CHECK(Production_UART_SendHeartbeatAll(&huart2, &request, arms, 2) == HAL_OK);
        finish_tx();
        response = decode_wire();
        CHECK(response.payload[3] == DEVICE_STATE_STANDBY && response.payload[6] == 0);
        CHECK(response.payload[9] == DEVICE_STATE_ALARM && response.payload[11] == 0);
        CHECK(response.payload[12] == 0x34 && response.payload[13] == 0x12);
        /* ESTOP is reported explicitly; a past fault is not a current alarm. */
        arms[1].sys_state = SYS_STATE_ESTOP;
        wire_length = 0U;
        CHECK(Production_UART_SendHeartbeatAll(&huart2, &request, arms, 2) == HAL_OK);
        finish_tx();
        response = decode_wire();
        CHECK(response.payload[9] == DEVICE_STATE_EMERGENCY_STOP && response.payload[11] == 1);
        CHECK(response.payload[12] == 0 && response.payload[13] == 0);

        /* Invalid requests produce no heartbeat event, even when an error ACK is sent. */
        request.payload_len = 1U;
        wire_length = 0U;
#if UART_RING_DIAG_ENABLE
        before = current_end();
#endif
        CHECK(Production_UART_SendHeartbeatAll(&huart2, &request, arms, 2) == HAL_OK);
#if UART_RING_DIAG_ENABLE
        CHECK(current_end() == before);
#endif
        finish_tx();
        response = decode_wire();
        CHECK(response.cmd == 0x83 && response.payload_len == 2);
        CHECK(response.payload[0] == ACK_RESULT_INVALID_PARAM);
        request.payload_len = 0U;
        for (uint8_t address = 0U; address <= 2U; address += 2U) {
            request.address = address;
            wire_length = 0U;
#if UART_RING_DIAG_ENABLE
            before = current_end();
#endif
            CHECK(Production_UART_SendHeartbeatAll(&huart2, &request, arms, 2) == HAL_ERROR);
            CHECK(wire_length == 0U);
#if UART_RING_DIAG_ENABLE
            CHECK(current_end() == before);
#endif
        }
        request.address = DEVICE_ADDRESS;
        request.version = 0U;
        wire_length = 0U;
#if UART_RING_DIAG_ENABLE
        before = current_end();
#endif
        CHECK(Production_UART_SendHeartbeatAll(&huart2, &request, arms, 2) == HAL_OK);
#if UART_RING_DIAG_ENABLE
        CHECK(current_end() == before);
#endif
        finish_tx();
        response = decode_wire();
        CHECK(response.payload_len == 2 && response.payload[0] == ACK_RESULT_INVALID_PARAM);
        request.version = PROTOCOL_VERSION;
        wire_length = 0U;
        CHECK(Production_UART_SendHeartbeatAll(&huart2, &request, arms, 1) == HAL_OK);
        finish_tx();
        response = decode_wire();
        CHECK(response.payload_len == 2 && response.payload[0] == ACK_RESULT_INVALID_STATE);
        CHECK(Production_UART_SendHeartbeatAll(&huart2, NULL, arms, 2) == HAL_ERROR);
    }

#if UART_RING_DIAG_ENABLE
    /* A fixed end avoids chasing events created by export itself. */
    end = current_end();
    uart_ring_get_trace(0, end, &page);
    before = page.next_after;
    uart_ring_diag_heartbeat(1, 99, CMD_HEARTBEAT);
    while (before < end) {
        uint16_t size = uart_ring_get_trace(before, end, &page);
        CHECK(size == 32 + page.count * 48 && size <= UART_MAX_DATA_LEN);
        CHECK(page.count > 0 && page.end_id == end);
        for (uint8_t i = 0; i < page.count; i++) {
            CHECK(page.events[i].id == before + i + 1);
        }
        before = page.next_after;
    }
    uart_ring_get_trace(end, end, &page);
    CHECK(page.count == 0 && page.next_after == end);

    /* Exercise real command response framing, CRC, sequence, and DMA chunking. */
    wire_length = 0;
    {
        UartFrame_t request = {0};
        UartReceiver_t receiver;
        uint8_t frames = 0;
        request.sequence = 0xBEEF;
        request.payload_len = 8;
        before = current_end();
        CHECK(Production_UART_SendDiagTrace(&huart2, 2, &request) == HAL_OK);
        finish_tx();
        CHECK(current_end() == before); /* Export must not generate its own TX history. */
        Production_UART_Init(&receiver);
        for (size_t i = 0; i < wire_length; i++) {
            frames += Production_UART_ReceiveByte(&receiver, wire[i]);
        }
        CHECK(frames == 1 && receiver.frame.cmd == 0xF4 && receiver.frame.sequence == 0xBEEF);
        CHECK(receiver.frame.address == 2 && receiver.frame.payload_len == 128);
        CHECK(receiver.frame.payload[0] == 1 && receiver.frame.payload[1] == 48);
        wire_length = 0;
        request.payload_len = 0;
        CHECK(Production_UART_SendDiagTrace(&huart2, 1, &request) == HAL_OK);
        finish_tx();
        Production_UART_Init(&receiver);
        frames = 0;
        for (size_t i = 0; i < wire_length; i++) {
            frames += Production_UART_ReceiveByte(&receiver, wire[i]);
        }
        CHECK(frames == 1 && receiver.frame.payload_len == 2);
        CHECK(receiver.frame.payload[0] == ACK_RESULT_INVALID_PARAM);
    }

    /* TX BUSY is reported verbatim; the existing retry behavior remains. */
    before = current_end();
    tx_result = HAL_BUSY;
    { uint8_t byte = 7; uart_ring_write(&huart2, &byte, 1); }
    event = find_event(before, UART_DIAG_TX_FAILED);
    CHECK(event.data[3] == HAL_BUSY);
    CHECK(find_event(before, UART_DIAG_TX_DISCONTINUITY).data[1] > 0);
    tx_result = HAL_OK;
    { uint8_t byte = 8; uart_ring_write(&huart2, &byte, 1); }
    finish_tx();

    for (uint16_t i = 0; i < 300; i++) { uart_ring_diag_heartbeat(1, i, CMD_HEARTBEAT); }
    uart_ring_get_trace(1, 0, &page);
    CHECK(page.flags & UART_DIAG_TRACE_LOST);
    CHECK(page.overwritten > 0 && page.events[0].id == page.oldest_id);
    uart_ring_get_trace(current_end() + 100, 0, &page);
    CHECK(page.flags & UART_DIAG_TRACE_AHEAD);
    CHECK(page.count == 0);
    /* Unsigned HAL tick arithmetic remains correct across timer rollover. */
    tick = UINT32_MAX - 500U;
    uart_ring_diag_sample();
    before = current_end();
    tick = 100;
    uart_ring_diag_sample();
    CHECK(current_end() == before);
    tick = 600;
    uart_ring_diag_sample();
    CHECK(current_end() == before + 2 && primask == 0);
    puts("PASS: combined heartbeat states/alarms/ESTOP/validation, legacy heartbeat, TX trace, snapshots, pagination, CRC, timer rollover");
#else
    /* Disabling diagnostics must retain legacy heartbeat and actual RX recovery. */
    {
        UartFrame_t response;
        uint8_t heartbeat[6] = {0, DEVICE_STATE_STANDBY, 1, 0, 0, 0};
        wire_length = 0U;
        CHECK(Production_UART_SendFrame(&huart2, 2, 0x1234, 0x82, heartbeat, 6) == HAL_OK);
        finish_tx();
        response = decode_wire();
        CHECK(wire_length == 17U && response.cmd == 0x82 && response.address == 2);
        CHECK(response.sequence == 0x1234 && response.payload_len == 6);
        CHECK(memcmp(response.payload, heartbeat, 6) == 0);
        huart2.ErrorCode = HAL_UART_ERROR_FE | HAL_UART_ERROR_NE;
        HAL_UART_ErrorCallback(&huart2);
        CHECK(huart2.ErrorCode == 0 && huart2.RxState == 1 && hdma_usart2_rx.counter == 256);
        memset(uart2_rx_dma_buffer, 0x42, sizeof(uart2_rx_dma_buffer));
        HAL_UARTEx_RxEventCallback(&huart2, 300);
        CHECK(uart_ring_rx_available(&huart2) == 256 && primask == 0);
    }
    puts("PASS: diagnostics disabled; combined heartbeat, legacy heartbeat, validation/CRC and RX recovery retained");
#endif
    return 0;
}
