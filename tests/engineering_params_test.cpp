#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>
#ifdef _MSC_VER
#define __attribute__(x)
#define isfinite(x) _finite(x)
static float roundf(float x) { return (float)(x < 0.0f ? ceil(x - 0.5f) : floor(x + 0.5f)); }
#endif
#include "production_uart.h"

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
#define ARM_COUNT 2U
#define MOTOR_AXIS_X1 0U
#define MOTOR_AXIS_Y1 1U
#define MOTOR_AXIS_Z1 2U
#define AxisOf(arm, axis) ((arm) * 3U + (axis))
#define SM_XAXIS(sm) AxisOf((sm)->arm_id, MOTOR_AXIS_X1)
#define SM_YAXIS(sm) AxisOf((sm)->arm_id, MOTOR_AXIS_Y1)
#define SM_ZAXIS(sm) AxisOf((sm)->arm_id, MOTOR_AXIS_Z1)
#define SM_XAXIS_ID(sm) SM_XAXIS(sm)
#define SM_YAXIS_ID(sm) SM_YAXIS(sm)
#define SM_ZAXIS_ID(sm) SM_ZAXIS(sm)
enum { SYS_STATE_STANDBY, SYS_STATE_RUNNING, SYS_STATE_PAUSE, SYS_STATE_HOMING, SYS_STATE_ERROR, SYS_STATE_ESTOP };
enum { WORK_STATE_IDLE, WORK_STATE_PICKUP };
enum { MOTOR_STATE_IDLE, MOTOR_STATE_RUNNING };
typedef struct { uint8_t count; } SampleQueue_t;
typedef struct {
    UART_HandleTypeDef *huart;
    uint8_t arm_id, dev_addr, sys_state, work_state;
    uint8_t vertical_adjust_pending, axis_adjust_pending, reset_pending, pause_pending;
    uint8_t reset_safe_raise_pending, estop_resume_safe_raise_pending, xy_ref_active;
    uint8_t rival_resume_start_accepted, conveyor_speed_update_pending;
    uint8_t has_current_sample, vacuum_on, zone_height_valid[5];
    uint8_t place_distance_valid, place_height_refresh_pending;
    float place_z_descent_mm, sample_place_z_descent_mm;
    SampleQueue_t sample_queue;
} SortingStateMachine_t;
static SortingStateMachine_t g_state_machine[ARM_COUNT];
static uint8_t moving[6], unreached[6], z_reference[2], xy_reference[6], resetting;
static int locked, sent, checks;
static UartFrame_t response;
static uint8_t ResetAllIsActive(void) { return resetting; }
static uint8_t SampleQueue_GetCount(const SampleQueue_t *q) { return q->count; }
static uint8_t Production_Motor_IsZReferenceActive(uint8_t arm) { return z_reference[arm]; }
static uint8_t Production_Motor_IsXYReferenceActive(unsigned axis) { return xy_reference[axis]; }
static int Axis_GetState(unsigned axis) { return moving[axis]; }
static int Production_Motor_IsReached(unsigned axis) { return !unreached[axis]; }
#define taskENTER_CRITICAL() do { CHECK(!locked); locked = 1; } while (0)
#define taskEXIT_CRITICAL() do { CHECK(locked); locked = 0; } while (0)
HAL_StatusTypeDef Production_UART_SendFrame(UART_HandleTypeDef *, uint8_t address,
    uint16_t seq, uint8_t cmd, const uint8_t *payload, uint16_t len) {
    CHECK(!locked && len <= UART_MAX_DATA_LEN);
    sent++;
    response.address = address;
    response.sequence = seq;
    response.cmd = cmd;
    response.payload_len = len;
    memcpy(response.payload, payload, len);
    return HAL_OK;
}
HAL_StatusTypeDef Production_UART_SendACK(UART_HandleTypeDef *uart, uint8_t address,
    uint8_t cmd, uint16_t seq, uint8_t result, uint8_t stage) {
    uint8_t data[2]; data[0] = result; data[1] = stage;
    return Production_UART_SendFrame(uart, address, seq, cmd | 0x80U, data, 2U);
}
#include "engineering_impl.h"

static void idle(void) {
    memset(g_state_machine, 0, sizeof(g_state_machine));
    memset(moving, 0, sizeof(moving)); memset(unreached, 0, sizeof(unreached));
    memset(z_reference, 0, sizeof(z_reference)); memset(xy_reference, 0, sizeof(xy_reference));
    resetting = 0;
    for (int arm = 0; arm < 2; arm++) { g_state_machine[arm].arm_id = (uint8_t)arm; g_state_machine[arm].dev_addr = (uint8_t)(arm + 1); }
}
static UartFrame_t request(uint8_t cmd, uint8_t id, int32_t value) {
    UartFrame_t f; memset(&f, 0, sizeof(f));
    f.address = 1; f.sequence = 0x1234; f.cmd = cmd;
    if (cmd == CMD_SET_ENGINEERING_PARAM) { f.payload_len = 5; f.payload[0] = id; Engineering_WriteI32LE(&f.payload[1], value); }
    return f;
}
static void send(UartFrame_t *f) {
    sent = 0; Engineering_ProcessCommand(&g_state_machine[0], f);
    Engineering_ProcessCommand(&g_state_machine[1], f);
    CHECK(!locked);
    if (sent) { CHECK(sent == 1 && response.address == 1 && response.sequence == f->sequence && response.cmd == (f->cmd | 0x80U)); }
}
static void expect_write(uint8_t id, int32_t value, uint8_t result) {
    int32_t before[9]; { for (uint8_t i = 0; i < 9; i++) before[i] = Engineering_GetValueUm(i + 1); }
    UartFrame_t f = request(CMD_SET_ENGINEERING_PARAM, id, value); send(&f);
    CHECK(sent == 1 && response.payload[0] == result && response.payload[1] == ACK_STAGE_COMPLETED);
    CHECK(response.payload_len == (result == 0 ? 7 : 2));
    if (!result) { CHECK(response.payload[2] == id && Engineering_ReadI32LE(&response.payload[3]) == value); }
    for (uint8_t i = 0; i < 9; i++) CHECK(Engineering_GetValueUm(i + 1) == ((!result && i + 1 == id) ? value : before[i]));
    checks++;
}
static void expect_bad_length(uint8_t cmd, uint16_t length) {
    UartFrame_t f = request(cmd, 4, 6000); f.payload_len = length; send(&f);
    CHECK(sent == 1 && response.payload_len == 2 && response.payload[0] == ACK_RESULT_INVALID_PARAM);
    checks++;
}
int main(void) {
    idle();
    CHECK(CMD_QUERY_ENGINEERING_PARAMS == 0x63 && CMD_SET_ENGINEERING_PARAM == 0x64);
    const int32_t defaults[9] = {56000,56000,5000,4000,18000,16000,509000,0,-5000};
    UartFrame_t f = request(CMD_QUERY_ENGINEERING_PARAMS, 0, 0); send(&f);
    CHECK(sent == 1 && response.payload_len == 48 && response.payload[0] == 0 && response.payload[1] == 1 && response.payload[2] == 9);
    for (uint8_t i = 0; i < 9; i++) { CHECK(response.payload[3 + 5*i] == i+1); CHECK(Engineering_ReadI32LE(&response.payload[4 + 5*i]) == defaults[i]); }
    checks++;
    { for (uint8_t id = 1; id <= 9; id++) { int32_t value = id == 7 ? 510000 : (id >= 8 ? -12345 : 6001); expect_write(id,value,0); expect_write(id,value,0); } }
    { for (uint8_t id = 1; id <= 9; id++) expect_write(id,defaults[id-1],0); }
    expect_write(0,0,6); expect_write(10,0,6); expect_write(255,0,6);
    { for (uint8_t id = 1; id <= 9; id++) {
        int32_t max_value = id <= 2 ? 200000 : (id <= 6 ? 50000 : (id == 7 ? 2000000 : 200000));
        int32_t min_value = id >= 8 ? -200000 : 0;
        expect_write(id,min_value-1,5); expect_write(id,max_value+1,5);
        expect_write(id,min_value,0); expect_write(id,max_value,0); expect_write(id,defaults[id-1],0);
    } }
    expect_write(7,509500,6); expect_write(8,(-2147483647 - 1),5); expect_write(9,2147483647,5);
    expect_bad_length(CMD_QUERY_ENGINEERING_PARAMS,1);
    expect_bad_length(CMD_SET_ENGINEERING_PARAM,0); expect_bad_length(CMD_SET_ENGINEERING_PARAM,4); expect_bad_length(CMD_SET_ENGINEERING_PARAM,6);
    f = request(CMD_SET_ENGINEERING_PARAM,4,6000);
    f.address=0; send(&f); CHECK(sent==0); f.address=2; send(&f); CHECK(sent==0);
    f.address=1; sent=0; Engineering_ProcessCommand(&g_state_machine[1],&f); CHECK(sent==0); checks++;
    { for (int arm=0; arm<2; arm++) {
        for (int state=1; state<=5; state++) { if (state==SYS_STATE_PAUSE) continue; idle(); g_state_machine[arm].sys_state=(uint8_t)state; expect_write(4,6000,1); }
        idle(); g_state_machine[arm].work_state=WORK_STATE_PICKUP; expect_write(4,6000,2);
        idle(); g_state_machine[arm].has_current_sample=1; expect_write(4,6000,2);
        idle(); g_state_machine[arm].sample_queue.count=1; expect_write(7,510000,2);
        idle(); g_state_machine[arm].vacuum_on=1; expect_write(4,6000,2);
        idle(); g_state_machine[arm].axis_adjust_pending=1; expect_write(4,6000,3);
        idle(); g_state_machine[arm].vertical_adjust_pending=1; expect_write(4,6000,3);
        idle(); g_state_machine[arm].reset_pending=1; expect_write(4,6000,7);
        idle(); g_state_machine[arm].pause_pending=1; expect_write(4,6000,7);
        idle(); g_state_machine[arm].reset_safe_raise_pending=1; expect_write(4,6000,7);
        idle(); g_state_machine[arm].estop_resume_safe_raise_pending=1; expect_write(4,6000,7);
        idle(); g_state_machine[arm].xy_ref_active=1; expect_write(4,6000,7);
        idle(); g_state_machine[arm].rival_resume_start_accepted=1; expect_write(4,6000,7);
        idle(); g_state_machine[arm].conveyor_speed_update_pending=1; expect_write(4,6000,7);
        idle(); z_reference[arm]=1; expect_write(4,6000,7);
        for (int axis=0; axis<3; axis++) {
            idle(); moving[arm*3+axis]=1; expect_write(4,6000,4);
            idle(); unreached[arm*3+axis]=1; expect_write(4,6000,4);
            if (axis<2) { idle(); xy_reference[arm*3+axis]=1; expect_write(4,6000,7); }
        }
    } }
    idle(); resetting=1; expect_write(4,6000,7);
    idle(); g_state_machine[0].sys_state=SYS_STATE_PAUSE; g_state_machine[1].sys_state=SYS_STATE_PAUSE; expect_write(4,6000,0);
    idle(); g_state_machine[1].sys_state=SYS_STATE_RUNNING; f=request(CMD_QUERY_ENGINEERING_PARAMS,0,0); send(&f); CHECK(sent==1 && response.payload_len==48); checks++;
    idle();
    for (int arm=0; arm<2; arm++) {
        memset(g_state_machine[arm].zone_height_valid,1,5); g_state_machine[arm].place_distance_valid=1;
        g_state_machine[arm].place_height_refresh_pending=1; g_state_machine[arm].place_z_descent_mm=40;
        g_state_machine[arm].sample_place_z_descent_mm=40;
    }
    expect_write(1,56000,0); CHECK(g_state_machine[0].zone_height_valid[0]==1);
    expect_write(3,6000,0); CHECK(g_state_machine[0].zone_height_valid[0]==1);
    expect_write(1,57000,0);
    for (int zone=0; zone<5; zone++) CHECK(!g_state_machine[0].zone_height_valid[zone] && g_state_machine[1].zone_height_valid[zone]);
    CHECK(!g_state_machine[0].place_distance_valid && !g_state_machine[0].place_height_refresh_pending);
    CHECK(g_state_machine[0].place_z_descent_mm==0 && g_state_machine[0].sample_place_z_descent_mm==0);
    CHECK(CalculatePlaceZDescent(0,100)==3 && CalculatePlaceZDescent(1,100)==4);
    CHECK(g_zcfg[0].place_offset_mm==-40 && g_zcfg[0].pickup_clamp_max_mm==171 && g_zcfg[1].pickup_clamp_max_mm==148);
    checks++;
    printf("PASS: %d engineering parameter scenarios (real handlers, defaults, setters and place calculation)\n",checks);
    return 0;
}
