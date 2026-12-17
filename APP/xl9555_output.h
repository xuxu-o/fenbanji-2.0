#ifndef XL9555_OUTPUT_H
#define XL9555_OUTPUT_H

#include "stm32h7xx_hal.h"

/* A2:A1:A0 = 0:0:1, so the 7-bit I2C address is 0x21. */
#define XL9555_OUTPUT_I2C_ADDR       (0x21U << 1)

/* Bit mapping: bit 0..7 = P00..P07, bit 8..15 = P10..P17. */
#define XL9555_PIN_P00               (1U << 0)
#define XL9555_PIN_P01               (1U << 1)
#define XL9555_PIN_P02               (1U << 2)
#define XL9555_PIN_P03               (1U << 3)
#define XL9555_PIN_P04               (1U << 4)
#define XL9555_PIN_P05               (1U << 5)
#define XL9555_PIN_P06               (1U << 6)
#define XL9555_PIN_P07               (1U << 7)
#define XL9555_PIN_P10               (1U << 8)
#define XL9555_PIN_P11               (1U << 9)
#define XL9555_PIN_P12               (1U << 10)
#define XL9555_PIN_P13               (1U << 11)
#define XL9555_PIN_P14               (1U << 12)
#define XL9555_PIN_P15               (1U << 13)
#define XL9555_PIN_P16               (1U << 14)
#define XL9555_PIN_P17               (1U << 15)

/* X1/X2 bit15/14, Y1/Y2 bit5/4, Z1/Z2 bit1/2, conveyor bit3. */
#define XL9555_DIRECTION_MASK        0xC03EU
#define XL9555_CONVEYOR_MASK         0x0008U

typedef enum {
    XL9555_DIAG_NONE = 0,
    XL9555_DIAG_LOCK,
    XL9555_DIAG_SHADOW,
    XL9555_DIAG_OUTPUT,
    XL9555_DIAG_CONFIG,
    XL9555_DIAG_PINS,
    XL9555_DIAG_WRITE,
    XL9555_DIAG_CONVEYOR_LOCK
} XL9555_DiagStage_t;

/* Fixed-size RAM snapshots; querying them never accesses I2C. */
typedef struct {
    uint32_t tick;
    uint32_t i2c_error;
    uint16_t expected;
    uint16_t outputs;
    uint16_t config;
    uint16_t pins;
    uint8_t operation;       /* 1=init/recover, 2=write, 3=write pin, 4=monitor; 6=host conveyor, 7=hold/check */
    uint8_t stage;
    uint8_t bit_index;       /* 0xFF for a whole-word operation */
    uint8_t requested_state;
    uint8_t attempt;
    uint8_t valid;           /* bit0=outputs, bit1=config, bit2=pins */
    uint8_t status;
    uint8_t reserved;
} XL9555_OutputSnapshot_t;

typedef struct {
    uint32_t write_ok_count;
    uint32_t fault_count;
    uint8_t fault_latched;
    uint8_t initialized;
    uint16_t reserved;
    XL9555_OutputSnapshot_t latest;
    XL9555_OutputSnapshot_t first_fault;
} XL9555_OutputDiag_t;

/* Independent 0x77/F7 stream; original 0x75 snapshot layout stays unchanged. */
#define XL9555_TRACE_CAPACITY       128U
#define XL9555_TRACE_BATCH_RECORDS  2U /* retained struct capacity/layout */
#define XL9555_TRACE_REPORT_RECORDS 1U /* one fault event per F7 frame */
#define XL9555_TRACE_DIRECTION_FAULT 3U
#define XL9555_TRACE_Z_REFERENCE_FAULT 4U
#define XL9555_TRACE_Z_REFERENCE_OP 8U
#define XL9555_TRACE_RX_VALID       0x08U
#define XL9555_TRACE_TX_ATTEMPTED   0x10U
#define XL9555_TRACE_TX_HAL_OK      0x20U

typedef struct {
    uint32_t event_id;
    uint32_t operation_id;
    uint32_t start_tick;
    uint32_t duration_ms;
    uint32_t i2c_error;
    uint16_t expected;
    uint16_t outputs;
    uint16_t config;
    uint16_t pins;
    uint8_t kind;            /* 3=direction fault, 4=Z reference fault with latest direction snapshot */
    uint8_t operation;       /* 1..4; 6=host conveyor write, 7=hold/check, 8=Z reference fault */
    uint8_t stage;
    uint8_t attempt;
    uint8_t bit_index;
    uint8_t requested_state;
    uint8_t status;
    uint8_t valid;           /* bits0..2=snapshot, bit3=RX, bit4=TX HAL called, bit5=TX HAL_OK */
    uint8_t address;         /* 7-bit I2C address, 0x21 */
    uint8_t reg;             /* direction TX register, FF when no write was prepared */
    uint8_t tx_len;
    uint8_t rx_len;
    uint8_t tx[4];           /* last prepared/attempted direction write: address/register/data */
    uint8_t rx[2];           /* final valid output-register (02/03) bytes, separate from TX */
    uint8_t rx_requested;
    uint8_t reserved;        /* kind=4: original ZReferenceFaultReason_t, otherwise 0 */
} XL9555_TraceRecord_t;

typedef struct {
    uint8_t version;         /* 1 */
    uint8_t message_type;    /* 1=unsolicited events, 2=0x77 control reply */
    uint8_t enabled;
    uint8_t count;
    uint32_t report_tick;
    uint32_t last_event_id;
    uint32_t dropped_events; /* ring overflow, not a count of I2C errors */
    uint32_t deferred_batches;
    uint16_t pending_events;
    uint16_t record_size;    /* 48 */
    XL9555_TraceRecord_t records[XL9555_TRACE_BATCH_RECORDS];
} XL9555_TraceBatch_t;

void XL9555_TraceSetEnabled(uint8_t enabled);
uint8_t XL9555_TracePeek(XL9555_TraceBatch_t *batch, uint8_t max_records);
void XL9555_TraceCommit(const XL9555_TraceBatch_t *batch);
void XL9555_TraceDeferred(void);
/* Confirmed Z faults only; RAM-only, no I2C/UART work. arm: 0=Z1, 1=Z2. */
void XL9555_TraceZReferenceFault(uint8_t arm, uint8_t reason);
/* Call only after that arm's homing/recovery actually completed. */
void XL9555_TraceZReferenceRecovered(uint8_t arm);

/* Create once in MX_FREERTOS_Init, before any task can use I2C3. */
HAL_StatusTypeDef XL9555_I2C_InitMutex(void);
HAL_StatusTypeDef XL9555_I2C_Lock(void);
void XL9555_I2C_Unlock(void);

HAL_StatusTypeDef XL9555_Output_IsReady(void);
HAL_StatusTypeDef XL9555_Output_Init(uint16_t initial_value);
HAL_StatusTypeDef XL9555_Output_Write(uint16_t value);
HAL_StatusTypeDef XL9555_Output_WritePin(uint8_t port,
                                         uint8_t pin,
                                         GPIO_PinState state);
/* Only the validated host 0x40 path may call this. No persistent unlock flag. */
HAL_StatusTypeDef XL9555_Output_SetConveyorFromHost(GPIO_PinState state);
HAL_StatusTypeDef XL9555_Output_ReadLatch(uint16_t *value);
HAL_StatusTypeDef XL9555_Output_ReadPins(uint16_t *value);
HAL_StatusTypeDef XL9555_Output_Check(void);
/* Explicit device reset only; all six axes and conveyor must already be stopped. */
HAL_StatusTypeDef XL9555_Output_Recover(void);
void XL9555_Output_GetDiag(XL9555_OutputDiag_t *diag);
/* RAM-only final guard before enabling pulses; callable with IRQs masked. */
uint8_t XL9555_Output_IsHealthy(void);

#endif
