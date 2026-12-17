#ifndef STACK_DIAG_H
#define STACK_DIAG_H

#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>

#define STACK_DIAG_TASK_COUNT 6U
#define STACK_DIAG_UNKNOWN    0xFFFFFFFFUL

/* Fixed order: defaultTask, StateMachine, UART_RX, SafetyMonitor, IDLE, timer. */
typedef struct {
    uint32_t total_bytes;
    uint32_t min_free_bytes; /* historical watermark; not instantaneous free space */
    uint32_t max_used_bytes;
} StackDiagTask_t;

/* Version 2: empty/00 request -> page 0 (116B); 01 -> page 1 (112B). */
typedef struct {
    uint8_t version;
    uint8_t task_count;
    uint8_t check_mode;
    uint8_t overflow_record_valid;
    uint32_t sample_tick;
    uint32_t reset_flags;
    uint32_t overflow_tick;
    uint32_t overflow_task_handle;
    uint32_t overflow_psp;
    uint32_t overflow_msp;
    uint32_t overflow_basepri;
    uint32_t overflow_primask;
    uint32_t overflow_last_min_free;
    uint8_t overflow_task_id; /* 1..6 in the order above; 255=unknown */
    uint8_t motion_blocked;
    uint8_t sampled_task_mask;
    uint8_t page;
    StackDiagTask_t tasks[STACK_DIAG_TASK_COUNT];
} StackDiag_t;

typedef enum {
    STACK_FAULT_NONE = 0,
    STACK_FAULT_TASK = 1,
    STACK_FAULT_MSP = 2,
    STACK_FAULT_HARD = 3,
    STACK_FAULT_MEMORY = 4,
    STACK_FAULT_BUS = 5,
    STACK_FAULT_USAGE = 6,
    STACK_FAULT_NMI = 7
} StackDiagFaultKind_t;

typedef struct {
    uint8_t version;
    uint8_t page;
    uint8_t fault_kind;
    uint8_t record_valid;
    uint32_t sample_tick;
    uint32_t reset_flags;
    uint32_t msp_bottom;
    uint32_t msp_top;
    uint32_t msp_total_bytes;
    uint32_t msp_min_free_bytes;
    uint32_t guard_state; /* 0=not armed, 1=intact, 2=damaged/boundary crossed */
    uint32_t fault_tick;
    uint32_t exc_return;
    uint32_t fault_sp;
    uint32_t pc;
    uint32_t lr;
    uint32_t xpsr;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t msp;
    uint32_t psp;
    uint32_t basepri;
    uint32_t primask;
    uint32_t task_handle;
    uint32_t valid_fields; /* bit0=core frame, bit1=BFAR, bit2=MMFAR */
    uint8_t task_id;
    uint8_t motion_blocked;
    uint8_t guard_at_fault;
    uint8_t reserved;
    uint32_t fault_msp_min_free;
    uint32_t guard_word0;
    uint32_t guard_word1;
} StackDiagFault_t;

void StackDiag_InitBoot(void);
void StackDiag_Sample(void);
void StackDiag_GetSnapshot(StackDiag_t *snapshot);
void StackDiag_GetFaultSnapshot(StackDiagFault_t *snapshot);
void StackDiag_InitMspGuard(void);
void StackDiag_SampleMspFromISR(void);
void StackDiag_MspFaultEntry(void);
/* Assembly fault wrappers switch to an independent stack before entering C. */
void StackDiag_RecordCpuFault(uint32_t kind, uint32_t exc_return, uint32_t fault_sp,
                            uint32_t original_msp);
uint8_t StackDiag_FaultCode(void);
uint8_t StackDiag_MotionBlocked(void);
void StackDiag_AcknowledgeOverflow(void); /* explicit accepted device reset only */
void StackDiag_RecordOverflow(TaskHandle_t task);

#endif
