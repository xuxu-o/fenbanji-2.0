#include "xl9555_output.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include <stddef.h>
#include <string.h>

extern I2C_HandleTypeDef hi2c3;

#define XL9555_REG_INPUT0       0x00U
#define XL9555_REG_OUTPUT0      0x02U
#define XL9555_REG_POLARITY0    0x04U
#define XL9555_REG_CONFIG0      0x06U
#define XL9555_I2C_TIMEOUT_MS   100U
#define XL9555_WRITE_RETRIES    1U

static osMutexId_t i2c_mutex;
static StaticSemaphore_t i2c_mutex_storage;
static uint16_t output_latch;
static uint16_t output_latch_inverse = 0xFFFFU;
/* Independent authorization: boot forward, updated only after a verified host command.
 * Do not derive this pair from output_latch or a hardware readback. */
static uint16_t conveyor_locked_bit;
static uint16_t conveyor_locked_inverse = 0xFFFFU;
static XL9555_OutputDiag_t output_diag;
typedef char SnapshotSizeCheck[(sizeof(XL9555_OutputSnapshot_t) == 24U) ? 1 : -1];
typedef char DiagSizeCheck[(sizeof(XL9555_OutputDiag_t) == 60U) ? 1 : -1];
typedef char TraceRecordSizeCheck[(sizeof(XL9555_TraceRecord_t) == 48U) ? 1 : -1];
typedef char TraceBatchSizeCheck[(sizeof(XL9555_TraceBatch_t) == 120U) ? 1 : -1];
typedef char TraceHeaderSizeCheck[(offsetof(XL9555_TraceBatch_t, records) == 24U) ? 1 : -1];
typedef char TraceTxOffsetCheck[(offsetof(XL9555_TraceRecord_t, tx) == 40U) ? 1 : -1];
typedef char TraceRxOffsetCheck[(offsetof(XL9555_TraceRecord_t, rx) == 44U) ? 1 : -1];

static XL9555_TraceRecord_t trace_records[XL9555_TRACE_CAPACITY];
static uint16_t trace_head, trace_tail, trace_count;
static uint32_t trace_event_id, trace_operation_id, trace_dropped, trace_deferred;
static volatile uint8_t trace_enabled = 1U;
static uint8_t trace_z_fault_latched[2];
/* Set only while the shared I2C3 mutex is owned; points to that caller's live snapshot. */
static XL9555_OutputSnapshot_t *trace_context;
static uint32_t trace_context_id;
/* One raw direction-write candidate, owned by the same I2C mutex as trace_context. */
static uint32_t trace_write_id;
static uint8_t trace_write_reg, trace_write_len, trace_write_flags;
static uint8_t trace_write_bytes[4];

static uint8_t TraceIsMotion(const XL9555_OutputSnapshot_t *snapshot)
{
    if (snapshot == NULL) {
        return 0U;
    }
    return ((snapshot->operation == 3U && snapshot->bit_index < 16U &&
             ((uint16_t)(1U << snapshot->bit_index) & XL9555_DIRECTION_MASK) != 0U) ||
            snapshot->operation == 6U || snapshot->operation == 7U) ? 1U : 0U;
}

static uint8_t TraceRememberWrite(uint8_t reg, const uint8_t *data, uint16_t size)
{
    if (!trace_enabled || !TraceIsMotion(trace_context) ||
        (reg != XL9555_REG_OUTPUT0 && reg != XL9555_REG_OUTPUT0 + 1U) ||
        data == NULL || size == 0U || size > 2U) {
        return 0U;
    }
    trace_write_id = trace_context_id;
    trace_write_reg = reg;
    trace_write_len = (uint8_t)(size + 2U);
    trace_write_flags = 0U;
    memset(trace_write_bytes, 0, sizeof(trace_write_bytes));
    trace_write_bytes[0] = (uint8_t)XL9555_OUTPUT_I2C_ADDR;
    trace_write_bytes[1] = reg;
    memcpy(&trace_write_bytes[2], data, size);
    return 1U;
}

static uint8_t ConveyorGuardHealthy(void)
{
    return ((conveyor_locked_bit & (uint16_t)~XL9555_CONVEYOR_MASK) == 0U &&
            (uint16_t)(conveyor_locked_bit ^ conveyor_locked_inverse) == 0xFFFFU) ? 1U : 0U;
}

/* Called with the shared I2C mutex owned. Authorization exists only in this call. */
static HAL_StatusTypeDef CheckConveyorValue(uint16_t value, uint8_t host_change,
                                           XL9555_OutputSnapshot_t *snapshot)
{
    uint16_t permitted = conveyor_locked_bit;
    if (snapshot == NULL) {
        return HAL_ERROR;
    }
    if (!ConveyorGuardHealthy()) {
        snapshot->stage = XL9555_DIAG_CONVEYOR_LOCK;
        return HAL_ERROR;
    }
    if (host_change) {
        if (snapshot->operation != 6U || snapshot->bit_index != 3U ||
            snapshot->requested_state > 1U) {
            snapshot->stage = XL9555_DIAG_CONVEYOR_LOCK;
            return HAL_ERROR;
        }
        permitted = snapshot->requested_state ? XL9555_CONVEYOR_MASK : 0U;
    }
    if ((value & XL9555_CONVEYOR_MASK) != permitted) {
        snapshot->stage = XL9555_DIAG_CONVEYOR_LOCK;
        return HAL_ERROR;
    }
    return HAL_OK;
}

static uint32_t TraceNextOperation(void)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t id;
    __disable_irq();
    id = ++trace_operation_id;
    __set_PRIMASK(primask);
    return id;
}

static void TraceAppend(XL9555_TraceRecord_t *record)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (trace_enabled) {
        record->event_id = ++trace_event_id;
        if (trace_count == XL9555_TRACE_CAPACITY) {
            trace_tail = (uint16_t)((trace_tail + 1U) % XL9555_TRACE_CAPACITY);
            trace_count--;
            trace_dropped++;
        }
        trace_records[trace_head] = *record;
        trace_head = (uint16_t)((trace_head + 1U) % XL9555_TRACE_CAPACITY);
        trace_count++;
    }
    __set_PRIMASK(primask);
}

static void TraceContextFields(XL9555_TraceRecord_t *record,
                               const XL9555_OutputSnapshot_t *snapshot, uint32_t id)
{
    record->operation_id = id;
    record->address = (uint8_t)(XL9555_OUTPUT_I2C_ADDR >> 1);
    record->reg = 0xFFU;
    record->bit_index = 0xFFU;
    record->requested_state = 0xFFU;
    if (snapshot != NULL) {
        record->operation = snapshot->operation;
        record->stage = snapshot->stage;
        record->attempt = snapshot->attempt;
        record->bit_index = snapshot->bit_index;
        record->requested_state = snapshot->requested_state;
        record->expected = snapshot->expected;
        record->outputs = snapshot->outputs;
        record->config = snapshot->config;
        record->pins = snapshot->pins;
        record->valid = snapshot->valid;
    }
}

/* Preserve the direction TX candidate; reads/retries are folded into one final summary. */
static HAL_StatusTypeDef TraceTransfer(uint8_t reg, uint8_t *data, uint16_t size, uint8_t read,
                                      uint8_t host_change)
{
    HAL_StatusTypeDef status;
    uint8_t blocked = 0U;
    uint8_t captured_write = 0U;
    /* Check the final output bytes as well as the prepared full output word.
     * A rejected attempt is recorded, but HAL is not called and no I2C bytes are sent. */
    if (!read && (reg == XL9555_REG_OUTPUT0 || reg == XL9555_REG_OUTPUT0 + 1U)) {
        if (trace_context == NULL ||
            CheckConveyorValue(trace_context->expected, host_change, trace_context) != HAL_OK ||
            (reg == XL9555_REG_OUTPUT0 &&
             CheckConveyorValue(data[0], host_change, trace_context) != HAL_OK)) {
            blocked = 1U;
        }
    }
    if (!read) {
        captured_write = TraceRememberWrite(reg, data, size);
    }
    if (blocked) {
        status = HAL_ERROR;
    } else if (read) {
        status = HAL_I2C_Mem_Read(&hi2c3, XL9555_OUTPUT_I2C_ADDR, reg,
                                 I2C_MEMADD_SIZE_8BIT, data, size, XL9555_I2C_TIMEOUT_MS);
    } else {
        status = HAL_I2C_Mem_Write(&hi2c3, XL9555_OUTPUT_I2C_ADDR, reg,
                                  I2C_MEMADD_SIZE_8BIT, data, size, XL9555_I2C_TIMEOUT_MS);
    }
    if (captured_write && !blocked) {
        trace_write_flags = XL9555_TRACE_TX_ATTEMPTED |
                            ((status == HAL_OK) ? XL9555_TRACE_TX_HAL_OK : 0U);
    }
    return status;
}

static void TraceResult(const XL9555_OutputSnapshot_t *snapshot, uint32_t id,
                         HAL_StatusTypeDef status)
{
    XL9555_TraceRecord_t record;
    if (!trace_enabled || snapshot == NULL || status == HAL_OK) {
        return;
    }
    memset(&record, 0, sizeof(record));
    TraceContextFields(&record, snapshot, id);
    record.kind = XL9555_TRACE_DIRECTION_FAULT;
    record.start_tick = snapshot->tick;
    record.duration_ms = HAL_GetTick() - snapshot->tick;
    record.status = (uint8_t)status;
    record.i2c_error = snapshot->i2c_error;
    /* A lock failure/early refusal must never borrow another operation's raw bytes. */
    if (trace_context == snapshot && trace_context_id == id && trace_write_id == id) {
        record.reg = trace_write_reg;
        record.tx_len = trace_write_len;
        record.valid |= trace_write_flags;
        memcpy(record.tx, trace_write_bytes, sizeof(record.tx));
    }
    /* RX is the final valid output-register word, not the entire read sequence. */
    if ((snapshot->valid & 1U) != 0U) {
        record.rx[0] = (uint8_t)snapshot->outputs;
        record.rx[1] = (uint8_t)(snapshot->outputs >> 8);
        record.rx_len = 2U;
        record.rx_requested = 2U;
        record.valid |= XL9555_TRACE_RX_VALID;
    }
    TraceAppend(&record);
}

void XL9555_TraceZReferenceFault(uint8_t arm, uint8_t reason)
{
    XL9555_TraceRecord_t record;
    uint32_t primask;
    if (arm >= 2U || reason == 0U) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    if (trace_z_fault_latched[arm]) {
        __set_PRIMASK(primask);
        return;
    }
    /* Opening the trace switch must not replay an already latched fault. */
    trace_z_fault_latched[arm] = 1U;
    if (!trace_enabled) {
        __set_PRIMASK(primask);
        return;
    }
    memset(&record, 0, sizeof(record));
    if (output_diag.latest.operation != 0U) {
        TraceContextFields(&record, &output_diag.latest, ++trace_operation_id);
        record.start_tick = output_diag.latest.tick;
        record.status = output_diag.latest.status;
        record.i2c_error = output_diag.latest.i2c_error;
        if ((record.valid & 1U) != 0U) {
            record.rx[0] = (uint8_t)record.outputs;
            record.rx[1] = (uint8_t)(record.outputs >> 8);
            record.rx_len = 2U;
            record.rx_requested = 2U;
            record.valid |= XL9555_TRACE_RX_VALID;
        }
    } else {
        TraceContextFields(&record, NULL, ++trace_operation_id);
        record.status = (uint8_t)HAL_ERROR;
        record.stage = XL9555_DIAG_SHADOW;
    }
    record.kind = XL9555_TRACE_Z_REFERENCE_FAULT;
    record.operation = XL9555_TRACE_Z_REFERENCE_OP;
    record.bit_index = (uint8_t)(arm + 1U);
    record.requested_state = 0xFFU;
    record.reserved = reason;
    TraceAppend(&record);
    __set_PRIMASK(primask);
}

void XL9555_TraceZReferenceRecovered(uint8_t arm)
{
    uint32_t primask;
    if (arm >= 2U) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    trace_z_fault_latched[arm] = 0U;
    __set_PRIMASK(primask);
}

void XL9555_TraceSetEnabled(uint8_t enabled)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    trace_enabled = enabled ? 1U : 0U;
    __set_PRIMASK(primask);
    /* Retain queued records and counters across enable/disable; no motion side effect. */
}

uint8_t XL9555_TracePeek(XL9555_TraceBatch_t *batch, uint8_t max_records)
{
    uint32_t primask;
    uint8_t index, count;
    if (batch == NULL) {
        return 0U;
    }
    memset(batch, 0, sizeof(*batch));
    batch->version = 1U;
    batch->record_size = sizeof(XL9555_TraceRecord_t);
    batch->report_tick = HAL_GetTick();
    if (max_records > XL9555_TRACE_REPORT_RECORDS) {
        max_records = XL9555_TRACE_REPORT_RECORDS;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    batch->enabled = trace_enabled;
    batch->last_event_id = trace_event_id;
    batch->dropped_events = trace_dropped;
    batch->deferred_batches = trace_deferred;
    batch->pending_events = trace_count;
    count = (trace_count < max_records) ? (uint8_t)trace_count : max_records;
    if (!trace_enabled) {
        count = 0U;
    }
    for (index = 0U; index < count; index++) {
        batch->records[index] = trace_records[(trace_tail + index) % XL9555_TRACE_CAPACITY];
    }
    batch->count = count;
    __set_PRIMASK(primask);
    return count;
}

void XL9555_TraceCommit(const XL9555_TraceBatch_t *batch)
{
    uint32_t last_id, primask;
    if (batch == NULL || batch->count == 0U || batch->count > XL9555_TRACE_REPORT_RECORDS) {
        return;
    }
    last_id = batch->records[batch->count - 1U].event_id;
    primask = __get_PRIMASK();
    __disable_irq();
    /* Producer may have overwritten old records while UART enqueued this batch. */
    while (trace_count != 0U && (int32_t)(trace_records[trace_tail].event_id - last_id) <= 0) {
        trace_tail = (uint16_t)((trace_tail + 1U) % XL9555_TRACE_CAPACITY);
        trace_count--;
    }
    __set_PRIMASK(primask);
}

void XL9555_TraceDeferred(void)
{
    trace_deferred++; /* only the UART_RX consumer changes this counter */
}

HAL_StatusTypeDef XL9555_I2C_InitMutex(void)
{
    osMutexAttr_t attr;
    if (i2c_mutex != NULL) {
        return HAL_OK;
    }
    if (__get_IPSR() != 0U || osKernelGetState() != osKernelReady) {
        return HAL_ERROR;
    }
    memset(&attr, 0, sizeof(attr));
    attr.name = "I2C3";
    attr.attr_bits = osMutexPrioInherit;
    attr.cb_mem = &i2c_mutex_storage;
    attr.cb_size = sizeof(i2c_mutex_storage);
    i2c_mutex = osMutexNew(&attr);
    return (i2c_mutex != NULL) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef XL9555_I2C_Lock(void)
{
    osKernelState_t state;
    /* Never run blocking I2C with the HAL timebase/pulse IRQs masked. */
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || __get_BASEPRI() != 0U) {
        return HAL_ERROR;
    }
    state = osKernelGetState();
    if (state == osKernelInactive || state == osKernelReady) {
        return HAL_OK; /* single-threaded startup */
    }
    if (state != osKernelRunning || i2c_mutex == NULL) {
        return HAL_ERROR;
    }
    return (osMutexAcquire(i2c_mutex, XL9555_I2C_TIMEOUT_MS) == osOK)
           ? HAL_OK : HAL_ERROR;
}

void XL9555_I2C_Unlock(void)
{
    if (osKernelGetState() == osKernelRunning && i2c_mutex != NULL) {
        (void)osMutexRelease(i2c_mutex);
    }
}

static HAL_StatusTypeDef WritePair(uint8_t reg, uint16_t value)
{
    uint8_t data[2];
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    /* One I2C transaction, but the chip still latches bytes sequentially. */
    return TraceTransfer(reg, data, 2U, 0U, 0U);
}

static HAL_StatusTypeDef ReadPair(uint8_t reg, uint16_t *value)
{
    uint8_t data[2];
    HAL_StatusTypeDef status;
    status = TraceTransfer(reg, data, 2U, 1U, 0U);
    if (status == HAL_OK) {
        *value = ((uint16_t)data[1] << 8) | data[0];
    }
    return status;
}

static XL9555_OutputSnapshot_t NewSnapshot(uint8_t operation, uint8_t bit, uint8_t state)
{
    XL9555_OutputSnapshot_t snapshot;
    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.tick = HAL_GetTick();
    snapshot.operation = operation;
    snapshot.bit_index = bit;
    snapshot.requested_state = state;
    return snapshot;
}

static HAL_StatusTypeDef Finish(XL9555_OutputSnapshot_t *snapshot, HAL_StatusTypeDef status,
                                uint32_t trace_id)
{
    uint32_t primask;
    snapshot->status = (uint8_t)status;
    snapshot->i2c_error = (snapshot->stage == XL9555_DIAG_CONVEYOR_LOCK) ? 0U : hi2c3.ErrorCode;
    primask = __get_PRIMASK();
    __disable_irq();
    output_diag.latest = *snapshot;
    if (status != HAL_OK) {
        if (output_diag.fault_count == 0U) {
            output_diag.first_fault = *snapshot;
        }
        output_diag.fault_count++;
        /* Keep the first transition and its queue insertion atomic across writers.
         * A shared hardware fault produces one F7, independent of affected arms. */
        if (!output_diag.fault_latched) {
            TraceResult(snapshot, trace_id, status);
        }
        output_diag.fault_latched = 1U;
    } else if (snapshot->operation == 1U || snapshot->operation == 2U ||
               snapshot->operation == 3U || snapshot->operation == 6U) {
        output_diag.write_ok_count++;
    }
    __set_PRIMASK(primask);
    if (trace_context_id == trace_id) {
        trace_context = NULL;
        trace_context_id = 0U;
    }
    return status;
}

static HAL_StatusTypeDef Verify(uint16_t expected, XL9555_OutputSnapshot_t *snapshot)
{
    HAL_StatusTypeDef status;
    snapshot->expected = expected;
    snapshot->valid = 0U;
    snapshot->stage = XL9555_DIAG_OUTPUT;
    status = ReadPair(XL9555_REG_OUTPUT0, &snapshot->outputs);
    if (status != HAL_OK) {
        return status;
    }
    snapshot->valid |= 1U;
    if (snapshot->outputs != expected) {
        return HAL_ERROR; /* includes EVERY other direction, especially conveyor */
    }
    snapshot->stage = XL9555_DIAG_CONFIG;
    status = ReadPair(XL9555_REG_CONFIG0, &snapshot->config);
    if (status != HAL_OK) {
        return status;
    }
    snapshot->valid |= 2U;
    if (snapshot->config != 0U) {
        return HAL_ERROR; /* do not silently reconfigure while motors are running */
    }
    snapshot->stage = XL9555_DIAG_PINS;
    status = ReadPair(XL9555_REG_INPUT0, &snapshot->pins);
    if (status != HAL_OK) {
        return status;
    }
    snapshot->valid |= 4U;
    if (((snapshot->pins ^ expected) & XL9555_DIRECTION_MASK) != 0U) {
        return HAL_ERROR;
    }
    snapshot->stage = XL9555_DIAG_NONE;
    return HAL_OK;
}

static HAL_StatusTypeDef CheckShadow(XL9555_OutputSnapshot_t *snapshot)
{
    snapshot->stage = XL9555_DIAG_SHADOW;
    snapshot->expected = output_latch;
    if (!output_diag.initialized || (uint16_t)(output_latch ^ output_latch_inverse) != 0xFFFFU) {
        return HAL_ERROR;
    }
    return CheckConveyorValue(output_latch, 0U, snapshot);
}

static HAL_StatusTypeDef VerifyStable(uint16_t expected, XL9555_OutputSnapshot_t *snapshot)
{
    uint8_t attempt;
    HAL_StatusTypeDef status = HAL_ERROR;
    for (attempt = 0U; attempt <= XL9555_WRITE_RETRIES; attempt++) {
        snapshot->attempt = attempt;
        status = Verify(expected, snapshot);
        if (status == HAL_OK ||
            ((snapshot->valid & 1U) && snapshot->outputs != expected) ||
            ((snapshot->valid & 2U) && snapshot->config != 0U) ||
            ((snapshot->valid & 4U) &&
             ((snapshot->pins ^ expected) & XL9555_DIRECTION_MASK) != 0U)) {
            break; /* retry transport failures, never accept/repair unexpected direction drift */
        }
    }
    return status;
}

HAL_StatusTypeDef XL9555_Output_IsReady(void)
{
    HAL_StatusTypeDef status;
    if (XL9555_I2C_Lock() != HAL_OK) {
        return HAL_ERROR;
    }
    status = HAL_I2C_IsDeviceReady(&hi2c3, XL9555_OUTPUT_I2C_ADDR, 3U, XL9555_I2C_TIMEOUT_MS);
    XL9555_I2C_Unlock();
    return status;
}

HAL_StatusTypeDef XL9555_Output_Init(uint16_t initial_value)
{
    XL9555_OutputSnapshot_t snapshot = NewSnapshot(1U, 0xFFU, 0xFFU);
    uint32_t trace_id = TraceNextOperation();
    HAL_StatusTypeDef status;
    uint8_t attempt;
    snapshot.expected = initial_value;
    snapshot.stage = XL9555_DIAG_LOCK;
    if (XL9555_I2C_Lock() != HAL_OK) {
        return Finish(&snapshot, HAL_ERROR, trace_id);
    }
    trace_context = &snapshot;
    trace_context_id = trace_id;
    status = CheckConveyorValue(initial_value, 0U, &snapshot);
    if (status != HAL_OK) {
        status = Finish(&snapshot, status, trace_id);
        XL9555_I2C_Unlock();
        return status; /* initialization/recovery cannot grant a new conveyor direction */
    }
    output_diag.initialized = 0U;
    status = HAL_ERROR;
    for (attempt = 0U; attempt <= XL9555_WRITE_RETRIES; attempt++) {
        snapshot.attempt = attempt;
        snapshot.stage = XL9555_DIAG_WRITE;
        snapshot.valid = 0U;
        status = WritePair(XL9555_REG_OUTPUT0, initial_value);
        if (status == HAL_OK) {
            status = WritePair(XL9555_REG_POLARITY0, 0U);
        }
        if (status == HAL_OK) {
            status = WritePair(XL9555_REG_CONFIG0, 0U);
        }
        if (status == HAL_OK) {
            status = Verify(initial_value, &snapshot);
        }
        if (status == HAL_OK) {
            status = CheckConveyorValue(initial_value, 0U, &snapshot);
        }
        if (status == HAL_OK) {
            output_latch = initial_value;
            output_latch_inverse = (uint16_t)~initial_value;
            output_diag.initialized = 1U;
            output_diag.fault_latched = 0U;
            break;
        }
        if (snapshot.stage == XL9555_DIAG_CONVEYOR_LOCK) {
            break;
        }
    }
    status = Finish(&snapshot, status, trace_id);
    XL9555_I2C_Unlock();
    return status;
}

static HAL_StatusTypeDef Apply(uint16_t value, uint8_t bit, uint8_t state, uint8_t operation,
                               uint8_t host_change)
{
    XL9555_OutputSnapshot_t snapshot = NewSnapshot(operation, bit, state);
    uint32_t trace_id = TraceNextOperation();
    HAL_StatusTypeDef status;
    uint8_t attempt;
    uint16_t target_mask;
    uint16_t expected;
    uint8_t data;
    if (output_diag.fault_latched) {
        snapshot.stage = XL9555_DIAG_SHADOW;
        snapshot.expected = output_latch;
        return HAL_ERROR; /* preserve first evidence until explicit reset */
    }
    snapshot.stage = XL9555_DIAG_LOCK;
    if (XL9555_I2C_Lock() != HAL_OK) {
        return Finish(&snapshot, HAL_ERROR, trace_id);
    }
    if (output_diag.fault_latched) {
        snapshot.stage = XL9555_DIAG_SHADOW;
        snapshot.expected = output_latch;
        XL9555_I2C_Unlock();
        return HAL_ERROR; /* another writer may have faulted while this task waited */
    }
    trace_context = &snapshot;
    trace_context_id = trace_id;
    status = CheckShadow(&snapshot);
    if (status != HAL_OK) {
        goto done;
    }
    if (host_change && bit == 3U && state <= 1U &&
        conveyor_locked_bit == (state ? XL9555_CONVEYOR_MASK : 0U)) {
        snapshot.operation = 7U; /* same direction: verify only, do not rewrite the low byte */
    }
    /* Compare against the last VERIFIED command; never adopt a corrupted hardware value. */
    status = VerifyStable(output_latch, &snapshot);
    if (status != HAL_OK) {
        goto done;
    }
    if (snapshot.operation == 7U) {
        status = CheckShadow(&snapshot);
        if (status == HAL_OK) {
            snapshot.stage = XL9555_DIAG_NONE;
        }
        goto done;
    }
    target_mask = (bit < 16U) ? (uint16_t)(1U << bit) : 0xFFFFU;
    expected = (bit < 16U) ? ((state == GPIO_PIN_SET) ? (output_latch | target_mask)
                              : (output_latch & (uint16_t)~target_mask)) : value;
    for (attempt = 0U; attempt <= XL9555_WRITE_RETRIES; attempt++) {
        snapshot.attempt = attempt;
        snapshot.expected = expected;
        snapshot.stage = XL9555_DIAG_WRITE;
        snapshot.valid = 0U;
        if (bit < 16U) {
            uint8_t candidate = (uint8_t)(expected >> ((bit / 8U) * 8U));
            TraceRememberWrite((uint8_t)(XL9555_REG_OUTPUT0 + bit / 8U), &candidate, 1U);
        }
        status = CheckConveyorValue(expected, host_change, &snapshot);
        if (status != HAL_OK) {
            break;
        }
        if (bit < 16U) {
            /* Write only the affected byte; Z/Y/conveyor commands never rewrite X byte. */
            data = (uint8_t)(expected >> ((bit / 8U) * 8U));
            status = TraceTransfer((uint8_t)(XL9555_REG_OUTPUT0 + bit / 8U), &data, 1U, 0U,
                                   host_change);
        } else {
            status = WritePair(XL9555_REG_OUTPUT0, expected);
        }
        if (status == HAL_OK) {
            status = Verify(expected, &snapshot);
        }
        if (status == HAL_OK) {
            /* Do not silently overwrite a damaged authorization pair during commit. */
            status = CheckConveyorValue(expected, host_change, &snapshot);
        }
        if (status == HAL_OK) {
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            output_latch = expected;
            output_latch_inverse = (uint16_t)~expected;
            if (host_change) {
                conveyor_locked_bit = expected & XL9555_CONVEYOR_MASK;
                conveyor_locked_inverse = (uint16_t)~conveyor_locked_bit;
            }
            __set_PRIMASK(primask);
            break;
        }
        if (snapshot.stage == XL9555_DIAG_CONVEYOR_LOCK) {
            break;
        }
        /* An unrelated bit/config/pin changed: stop, do not "repair" running directions. */
        if ((snapshot.valid & 1U) &&
            ((snapshot.outputs ^ expected) & (uint16_t)~target_mask) != 0U) {
            break;
        }
        if ((snapshot.valid & 2U) && snapshot.config != 0U) {
            break;
        }
        if ((snapshot.valid & 4U) &&
            ((snapshot.pins ^ expected) & XL9555_DIRECTION_MASK & (uint16_t)~target_mask) != 0U) {
            break;
        }
    }
done:
    status = Finish(&snapshot, status, trace_id);
    XL9555_I2C_Unlock();
    return status;
}

HAL_StatusTypeDef XL9555_Output_Write(uint16_t value)
{
    return Apply(value, 0xFFU, 0xFFU, 2U, 0U);
}

HAL_StatusTypeDef XL9555_Output_WritePin(uint8_t port, uint8_t pin, GPIO_PinState state)
{
    if (port > 1U || pin > 7U || (state != GPIO_PIN_SET && state != GPIO_PIN_RESET)) {
        return HAL_ERROR;
    }
    return Apply(0U, (uint8_t)(port * 8U + pin), (uint8_t)state, 3U, 0U);
}

HAL_StatusTypeDef XL9555_Output_SetConveyorFromHost(GPIO_PinState state)
{
    if (state != GPIO_PIN_SET && state != GPIO_PIN_RESET) {
        return HAL_ERROR;
    }
    return Apply(0U, 3U, (uint8_t)state, 6U, 1U);
}

static HAL_StatusTypeDef ReadLocked(uint8_t reg, uint16_t *value)
{
    HAL_StatusTypeDef status;
    XL9555_OutputSnapshot_t snapshot = NewSnapshot(5U, 0xFFU, 0xFFU);
    uint32_t trace_id = TraceNextOperation();
    if (value == NULL) {
        return HAL_ERROR;
    }
    snapshot.stage = XL9555_DIAG_LOCK;
    if (XL9555_I2C_Lock() != HAL_OK) {
        return HAL_ERROR;
    }
    trace_context = &snapshot;
    trace_context_id = trace_id;
    snapshot.stage = (reg == XL9555_REG_OUTPUT0) ? XL9555_DIAG_OUTPUT : XL9555_DIAG_PINS;
    status = ReadPair(reg, value);
    if (status == HAL_OK) {
        if (reg == XL9555_REG_OUTPUT0) {
            snapshot.outputs = *value;
            snapshot.valid = 1U;
        } else {
            snapshot.pins = *value;
            snapshot.valid = 4U;
        }
        snapshot.stage = XL9555_DIAG_NONE;
    }
    snapshot.i2c_error = hi2c3.ErrorCode;
    trace_context = NULL;
    trace_context_id = 0U;
    XL9555_I2C_Unlock();
    return status;
}

HAL_StatusTypeDef XL9555_Output_ReadLatch(uint16_t *value)
{
    return ReadLocked(XL9555_REG_OUTPUT0, value);
}

HAL_StatusTypeDef XL9555_Output_ReadPins(uint16_t *value)
{
    return ReadLocked(XL9555_REG_INPUT0, value);
}

HAL_StatusTypeDef XL9555_Output_Check(void)
{
    XL9555_OutputSnapshot_t snapshot = NewSnapshot(4U, 0xFFU, 0xFFU);
    uint32_t trace_id = TraceNextOperation();
    HAL_StatusTypeDef status;
    if (output_diag.fault_latched) {
        return HAL_ERROR;
    }
    snapshot.stage = XL9555_DIAG_LOCK;
    if (XL9555_I2C_Lock() != HAL_OK) {
        return Finish(&snapshot, HAL_ERROR, trace_id);
    }
    if (output_diag.fault_latched) {
        XL9555_I2C_Unlock();
        return HAL_ERROR;
    }
    trace_context = &snapshot;
    trace_context_id = trace_id;
    status = CheckShadow(&snapshot);
    if (status == HAL_OK) {
        status = VerifyStable(output_latch, &snapshot);
    }
    status = Finish(&snapshot, status, trace_id);
    XL9555_I2C_Unlock();
    return status;
}

HAL_StatusTypeDef XL9555_Output_Recover(void)
{
    if ((uint16_t)(output_latch ^ output_latch_inverse) != 0xFFFFU) {
        XL9555_OutputSnapshot_t snapshot = NewSnapshot(1U, 0xFFU, 0xFFU);
        snapshot.stage = XL9555_DIAG_SHADOW;
        snapshot.expected = output_latch;
        return Finish(&snapshot, HAL_ERROR, TraceNextOperation());
    }
    return XL9555_Output_Init(output_latch);
}

void XL9555_Output_GetDiag(XL9555_OutputDiag_t *diag)
{
    uint32_t primask;
    if (diag == NULL) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    *diag = output_diag;
    __set_PRIMASK(primask);
}

uint8_t XL9555_Output_IsHealthy(void)
{
    return (!output_diag.fault_latched && output_diag.initialized &&
            (uint16_t)(output_latch ^ output_latch_inverse) == 0xFFFFU &&
            ConveyorGuardHealthy() &&
            (output_latch & XL9555_CONVEYOR_MASK) == conveyor_locked_bit) ? 1U : 0U;
}
