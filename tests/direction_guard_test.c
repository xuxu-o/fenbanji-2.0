#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "xl9555_output.h"
#include "XL9555.h"
#include "cmsis_os2.h"

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

I2C_HandleTypeDef hi2c3;
static osKernelState_t kernel = osKernelReady;
static uint32_t primask, basepri, ipsr;
static int mutex_held, fail_mutex_new, fail_mutex_acquire;
static int read_count, write_count, fail_reads, fail_writes;
static int corrupt_other_bit, lose_target_once, pin_override;
static uint8_t regs[8], input_regs[8];
static uint16_t last_write_reg, last_write_size;
static uint32_t tick;
static int inject_lock_fault_on_read;

uint32_t __get_IPSR(void) { return ipsr; }
uint32_t __get_PRIMASK(void) { return primask; }
uint32_t __get_BASEPRI(void) { return basepri; }
void __disable_irq(void) { primask = 1U; }
void __set_PRIMASK(uint32_t value) { primask = value; }
uint32_t HAL_GetTick(void) { return ++tick; }
osKernelState_t osKernelGetState(void) { return kernel; }
osMutexId_t osMutexNew(const osMutexAttr_t *attr) {
    CHECK(attr->cb_mem != NULL && attr->cb_size > 0U);
    CHECK(kernel == osKernelReady);
    return fail_mutex_new ? NULL : (osMutexId_t)1;
}
osStatus_t osMutexAcquire(osMutexId_t id, uint32_t timeout) {
    CHECK(id != NULL && timeout != 0U && timeout != 0xFFFFFFFFU);
    if (fail_mutex_acquire || mutex_held) { return osErrorTimeout; }
    mutex_held = 1;
    return osOK;
}
osStatus_t osMutexRelease(osMutexId_t id) {
    CHECK(id != NULL && mutex_held);
    mutex_held = 0;
    return osOK;
}
static void CheckBusLock(void) {
    CHECK(primask == 0U && basepri == 0U && ipsr == 0U);
    if (kernel == osKernelRunning) { CHECK(mutex_held); }
}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *h, uint16_t addr, uint16_t reg,
                                 uint16_t mode, uint8_t *data, uint16_t size, uint32_t timeout) {
    uint8_t *source;
    (void)h; (void)mode; (void)timeout;
    CheckBusLock();
    read_count++;
    if (inject_lock_fault_on_read) {
        inject_lock_fault_on_read = 0;
        CHECK(XL9555_Output_WritePin(0, 2, GPIO_PIN_SET) == HAL_ERROR);
    }
    if (fail_reads > 0) { fail_reads--; hi2c3.ErrorCode = 0x1234U; return HAL_TIMEOUT; }
    CHECK(size == 2U && (uint32_t)reg + size <= sizeof(regs));
    source = (addr == XL9555_OUTPUT_I2C_ADDR) ? regs : input_regs;
    if (addr == XL9555_OUTPUT_I2C_ADDR && reg == 0U) {
        data[0] = pin_override ? (uint8_t)(regs[2] ^ 8U) : regs[2];
        data[1] = regs[3];
    } else { memcpy(data, source + reg, size); }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *h, uint16_t addr, uint16_t reg,
                                  uint16_t mode, uint8_t *data, uint16_t size, uint32_t timeout) {
    uint8_t *dest;
    (void)h; (void)mode; (void)timeout;
    CheckBusLock();
    write_count++;
    last_write_reg = reg;
    last_write_size = size;
    if (fail_writes > 0) { fail_writes--; hi2c3.ErrorCode = 0x5678U; return HAL_TIMEOUT; }
    CHECK((uint32_t)reg + size <= sizeof(regs));
    dest = (addr == XL9555_OUTPUT_I2C_ADDR) ? regs : input_regs;
    memcpy(dest + reg, data, size);
    if (addr == XL9555_OUTPUT_I2C_ADDR && reg == 2U) {
        if (corrupt_other_bit) { regs[2] |= 8U; }
        if (lose_target_once) { regs[2] &= (uint8_t)~2U; lose_target_once = 0; }
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *h, uint16_t addr,
                                     uint32_t trials, uint32_t timeout) {
    (void)h; (void)addr; (void)trials; (void)timeout;
    CheckBusLock(); return HAL_OK;
}
void SafetyMonitor_OnGpioExti(uint16_t pin) { (void)pin; }

int main(int argc, char **argv) {
    int scenario;
    uint16_t input;
    XL9555_TraceBatch_t batch;
    unsigned int i;
    XL9555_OutputDiag_t before, after;
    CHECK(argc == 2);
    scenario = atoi(argv[1]);
    CHECK(sizeof(XL9555_OutputDiag_t) == 60U);
    if (scenario == 19) { /* A reference fault before any direction snapshot. */
        XL9555_TraceZReferenceFault(1U, 10U);
        CHECK(XL9555_TracePeek(&batch, 1U) == 1U);
        CHECK(batch.records[0].kind == XL9555_TRACE_Z_REFERENCE_FAULT);
        CHECK(batch.records[0].operation == XL9555_TRACE_Z_REFERENCE_OP);
        CHECK(batch.records[0].bit_index == 2U && batch.records[0].reserved == 10U);
        CHECK(batch.records[0].valid == 0U && batch.records[0].start_tick == 0U);
        CHECK(batch.records[0].tx_len == 0U && batch.records[0].rx_len == 0U);
    } else if (scenario == 25) { /* Failed initialization is also a first direction fault. */
        fail_writes = 2;
        CHECK(XL9555_Output_Init(0U) == HAL_TIMEOUT);
        CHECK(XL9555_TracePeek(&batch, 1U) == 1U);
        CHECK(batch.records[0].operation == 1U && batch.records[0].status == HAL_TIMEOUT);
        CHECK(batch.records[0].tx_len == 0U);
    } else if (scenario == 12) {
        fail_mutex_new = 1;
        CHECK(XL9555_I2C_InitMutex() == HAL_ERROR);
        kernel = osKernelRunning;
        CHECK(XL9555_Read_Input(&input) == HAL_ERROR);
        CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_ERROR);
        CHECK(read_count == 0 && write_count == 0);
    } else {
        CHECK(XL9555_Output_Init(0U) == HAL_OK);
        CHECK(XL9555_I2C_InitMutex() == HAL_OK);
        kernel = osKernelRunning;
        read_count = write_count = 0;
        CHECK(XL9555_TracePeek(&batch, 1U) == 0U); /* Successful boot is silent. */
        switch (scenario) {
        case 1: /* Normal two-Z motion preserves conveyor and X byte. */
            CHECK(XL9555_Output_WritePin(1, 7, GPIO_PIN_SET) == HAL_OK);
            CHECK(last_write_reg == 3U && last_write_size == 1U);
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_OK);
            CHECK(XL9555_Output_WritePin(0, 2, GPIO_PIN_SET) == HAL_OK);
            CHECK(regs[2] == 6U && regs[3] == 0x80U);
            CHECK(last_write_reg == 2U && last_write_size == 1U);
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_RESET) == HAL_OK);
            CHECK(XL9555_Output_WritePin(0, 2, GPIO_PIN_RESET) == HAL_OK);
            CHECK(regs[2] == 0U && regs[3] == 0x80U);
            break;
        case 2: /* Existing conveyor corruption is rejected before any write. */
            regs[2] = 8U;
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_ERROR);
            CHECK(write_count == 0);
            XL9555_Output_GetDiag(&after);
            CHECK(after.first_fault.stage == XL9555_DIAG_OUTPUT);
            CHECK(after.first_fault.expected == 0U && after.first_fault.outputs == 8U);
            break;
        case 3: /* Target Z bit correct but conveyor wrong: old check accepted this. */
            corrupt_other_bit = 1;
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_ERROR);
            CHECK(write_count == 1 && regs[2] == 10U);
            XL9555_Output_GetDiag(&after);
            CHECK(after.first_fault.expected == 2U && after.first_fault.outputs == 10U);
            break;
        case 4: /* Failed target bit is retried against the same commanded value. */
            lose_target_once = 1;
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_OK);
            CHECK(write_count == 2 && regs[2] == 2U);
            break;
        case 5:
            fail_writes = 1;
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_OK);
            CHECK(write_count == 2 && regs[2] == 2U);
            break;
        case 6:
            fail_reads = 2;
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_TIMEOUT);
            CHECK(read_count == 2 && write_count == 0);
            break;
        case 7: /* A chip reset/configuration drift cannot be called a successful DIR write. */
            regs[6] = 0xFFU;
            CHECK(XL9555_Output_Check() == HAL_ERROR);
            XL9555_Output_GetDiag(&after);
            CHECK(after.first_fault.stage == XL9555_DIAG_CONFIG);
            CHECK(after.first_fault.config == 0xFFU && write_count == 0);
            break;
        case 8: /* Correct output latch but wrong physical chip pin is caught. */
            pin_override = 1;
            CHECK(XL9555_Output_Check() == HAL_ERROR);
            XL9555_Output_GetDiag(&after);
            CHECK(after.first_fault.stage == XL9555_DIAG_PINS && after.first_fault.pins == 8U);
            break;
        case 9: /* Input and output use the SAME mutex; no unlocked HAL fallback. */
            CHECK(XL9555_I2C_Lock() == HAL_OK);
            CHECK(XL9555_Read_Input(&input) == HAL_ERROR);
            CHECK(read_count == 0);
            XL9555_I2C_Unlock();
            input_regs[0] = 0x34U; input_regs[1] = 0x12U;
            CHECK(XL9555_Read_Input(&input) == HAL_OK && input == 0x1234U);
            CHECK(XL9555_Output_Check() == HAL_OK && !mutex_held);
            break;
        case 10: /* Calling from a critical section must never start blocking I2C. */
            basepri = 0x50U; primask = 1U;
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_ERROR);
            CHECK(read_count == 0 && write_count == 0 && primask == 1U);
            basepri = primask = 0U;
            break;
        case 11: /* First evidence survives further calls, RAM queries and explicit recovery. */
            regs[2] = 8U;
            CHECK(XL9555_Output_Check() == HAL_ERROR);
            XL9555_Output_GetDiag(&before);
            read_count = write_count = 0;
            CHECK(XL9555_Output_WritePin(0, 2, GPIO_PIN_SET) == HAL_ERROR);
            XL9555_Output_GetDiag(&after);
            CHECK(memcmp(&before.first_fault, &after.first_fault, sizeof(before.first_fault)) == 0);
            CHECK(read_count == 0 && write_count == 0);
            CHECK(XL9555_Output_Recover() == HAL_OK && regs[2] == 0U);
            XL9555_Output_GetDiag(&after);
            CHECK(!after.fault_latched);
            CHECK(memcmp(&before.first_fault, &after.first_fault, sizeof(before.first_fault)) == 0);
            CHECK(XL9555_Output_WritePin(0, 2, GPIO_PIN_SET) == HAL_OK);
            break;
        case 13: /* Normal motion and conveyor commands never occupy the event queue. */
            for (i = 0U; i < 100U; i++) {
                CHECK(XL9555_Output_WritePin(0, 1, (i & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET) == HAL_OK);
                CHECK(XL9555_Output_Check() == HAL_OK);
                CHECK(XL9555_Output_SetConveyorFromHost((i & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET) == HAL_OK);
            }
            CHECK(XL9555_Output_SetConveyorFromHost(GPIO_PIN_SET) == HAL_OK);
            CHECK(XL9555_TracePeek(&batch, 1U) == 0U && batch.last_event_id == 0U);
            break;
        case 14: /* First periodic fault, failed reset, successful recovery, new fault. */
            regs[2] = 8U;
            CHECK(XL9555_Output_Check() == HAL_ERROR);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U);
            CHECK(batch.records[0].operation == 4U && batch.records[0].bit_index == 0xFFU);
            CHECK(batch.records[0].outputs == 8U && batch.records[0].tx_len == 0U);
            for (i = 0U; i < 20U; i++) {
                CHECK(XL9555_Output_Check() == HAL_ERROR);
                CHECK(XL9555_Output_WritePin(0, 2, GPIO_PIN_SET) == HAL_ERROR);
            }
            fail_writes = 2;
            CHECK(XL9555_Output_Recover() == HAL_TIMEOUT);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U && batch.pending_events == 1U);
            XL9555_TraceCommit(&batch);
            CHECK(XL9555_Output_Recover() == HAL_OK);
            regs[6] = 1U;
            CHECK(XL9555_Output_Check() == HAL_ERROR);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U);
            CHECK(batch.records[0].event_id == 2U && batch.records[0].stage == XL9555_DIAG_CONFIG);
            break;
        case 15: /* Final write timeout retains this operation's attempted TX. */
            fail_writes = 2;
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_TIMEOUT);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U);
            CHECK(batch.records[0].status == HAL_TIMEOUT && batch.records[0].stage == XL9555_DIAG_WRITE);
            CHECK(batch.records[0].tx_len == 3U && batch.records[0].tx[2] == 2U);
            CHECK((batch.records[0].valid & XL9555_TRACE_TX_ATTEMPTED) != 0U);
            CHECK((batch.records[0].valid & XL9555_TRACE_TX_HAL_OK) == 0U);
            break;
        case 16: /* Same conveyor direction: silent success, failure has no borrowed TX. */
            CHECK(XL9555_Output_SetConveyorFromHost(GPIO_PIN_SET) == HAL_OK);
            CHECK(XL9555_Output_SetConveyorFromHost(GPIO_PIN_SET) == HAL_OK);
            regs[2] = 0U;
            CHECK(XL9555_Output_SetConveyorFromHost(GPIO_PIN_SET) == HAL_ERROR);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U);
            CHECK(batch.records[0].operation == 7U && batch.records[0].tx_len == 0U);
            CHECK(batch.records[0].expected == 8U && batch.records[0].outputs == 0U);
            break;
        case 17: /* Unauthorized conveyor change still fails and reports the direction lock. */
            CHECK(XL9555_Output_WritePin(0, 3, GPIO_PIN_SET) == HAL_ERROR);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U);
            CHECK(batch.records[0].stage == XL9555_DIAG_CONVEYOR_LOCK);
            CHECK((batch.records[0].valid & XL9555_TRACE_TX_ATTEMPTED) == 0U);
            CHECK(batch.records[0].i2c_error == 0U);
            break;
        case 18: /* Reference events preserve an OK snapshot and latch independently per arm. */
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_OK);
            XL9555_Output_GetDiag(&before);
            read_count = write_count = 0;
            XL9555_TraceZReferenceFault(0U, 2U);
            XL9555_TraceZReferenceFault(0U, 8U);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U && batch.pending_events == 1U);
            CHECK(batch.records[0].kind == XL9555_TRACE_Z_REFERENCE_FAULT);
            CHECK(batch.records[0].operation == XL9555_TRACE_Z_REFERENCE_OP);
            CHECK(batch.records[0].status == HAL_OK && batch.records[0].reserved == 2U);
            CHECK(batch.records[0].start_tick == before.latest.tick && batch.records[0].duration_ms == 0U);
            CHECK(batch.records[0].requested_state == 0xFFU && batch.records[0].bit_index == 1U);
            CHECK(batch.records[0].tx_len == 0U && batch.records[0].rx_len == 2U);
            XL9555_TraceCommit(&batch);
            XL9555_TraceZReferenceFault(1U, 10U);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U && batch.records[0].bit_index == 2U);
            XL9555_TraceCommit(&batch);
            XL9555_TraceZReferenceFault(0U, 13U);
            CHECK(XL9555_TracePeek(&batch, 1U) == 0U);
            XL9555_TraceZReferenceRecovered(0U);
            XL9555_TraceZReferenceFault(0U, 14U);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U && batch.records[0].event_id == 3U);
            CHECK(batch.records[0].reserved == 14U);
            XL9555_Output_GetDiag(&after);
            CHECK(memcmp(&before, &after, sizeof(before)) == 0);
            CHECK(read_count == 0 && write_count == 0);
            break;
        case 20: /* Enabling diagnostics cannot replay a fault first seen while disabled. */
            XL9555_TraceSetEnabled(0U);
            regs[2] = 8U;
            CHECK(XL9555_Output_Check() == HAL_ERROR);
            XL9555_TraceSetEnabled(1U);
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_ERROR);
            CHECK(XL9555_TracePeek(&batch, 1U) == 0U && batch.last_event_id == 0U);
            CHECK(XL9555_Output_Recover() == HAL_OK);
            regs[2] = 8U;
            CHECK(XL9555_Output_Check() == HAL_ERROR);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U && batch.records[0].event_id == 1U);
            break;
        case 21:
            XL9555_TraceSetEnabled(0U);
            XL9555_TraceZReferenceFault(0U, 8U);
            XL9555_TraceSetEnabled(1U);
            XL9555_TraceZReferenceFault(0U, 8U);
            CHECK(XL9555_TracePeek(&batch, 1U) == 0U);
            XL9555_TraceZReferenceRecovered(0U);
            XL9555_TraceZReferenceFault(0U, 8U);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U);
            break;
        case 22: /* Invalid API arguments and independent read failures are not direction faults. */
            CHECK(XL9555_Output_WritePin(2U, 1U, GPIO_PIN_SET) == HAL_ERROR);
            CHECK(XL9555_Output_SetConveyorFromHost((GPIO_PinState)2) == HAL_ERROR);
            XL9555_TraceZReferenceFault(2U, 2U);
            XL9555_TraceZReferenceFault(0U, 0U);
            XL9555_TraceZReferenceRecovered(2U);
            fail_reads = 1;
            CHECK(XL9555_Output_ReadLatch(&input) == HAL_TIMEOUT);
            CHECK(XL9555_TracePeek(&batch, 1U) == 0U);
            break;
        case 23: /* Buffer accounting and switch retention still work for genuine episodes. */
            for (i = 0U; i < XL9555_TRACE_CAPACITY + 2U; i++) {
                XL9555_TraceZReferenceRecovered(0U);
                XL9555_TraceZReferenceFault(0U, 9U);
            }
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U);
            CHECK(batch.pending_events == XL9555_TRACE_CAPACITY && batch.dropped_events == 2U);
            CHECK(batch.records[0].event_id == 3U && batch.record_size == 48U);
            XL9555_TraceDeferred();
            XL9555_TraceSetEnabled(0U);
            CHECK(XL9555_TracePeek(&batch, 1U) == 0U && batch.pending_events == XL9555_TRACE_CAPACITY);
            XL9555_TraceSetEnabled(1U);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U && batch.deferred_batches == 1U);
            XL9555_TraceCommit(&batch);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U && batch.records[0].event_id == 4U);
            break;
        case 24: /* Another caller can fail its lock during a live operation; no TX borrowing. */
            inject_lock_fault_on_read = 1;
            CHECK(XL9555_Output_WritePin(0, 1, GPIO_PIN_SET) == HAL_OK);
            CHECK(XL9555_TracePeek(&batch, 1U) == 1U && batch.pending_events == 1U);
            CHECK(batch.records[0].stage == XL9555_DIAG_LOCK && batch.records[0].bit_index == 2U);
            CHECK(batch.records[0].tx_len == 0U && !XL9555_Output_IsHealthy());
            break;
        default: CHECK(0);
        }
    }
    if (scenario <= 12) {
        uint8_t has_fault = (scenario != 1 && scenario != 4 && scenario != 5 && scenario != 9);
        CHECK(XL9555_TracePeek(&batch, 1U) == has_fault);
        CHECK(batch.pending_events == has_fault);
        if (has_fault) {
            CHECK(batch.records[0].kind == XL9555_TRACE_DIRECTION_FAULT);
            CHECK(batch.records[0].status != HAL_OK && batch.records[0].event_id == 1U);
        }
    }
    CHECK(!mutex_held);
    printf("direction guard scenario %d passed\n", scenario);
    return 0;
}
