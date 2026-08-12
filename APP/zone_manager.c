/**
  ******************************************************************************
  * @file           : zone_manager.c
  * @brief          : 区域管理模块实现
  ******************************************************************************
  * @attention
  *
  * 本模块管理8个分拣区域（6样品区 + 2珍珠棉区）：
  * - 区域坐标配置
  * - 珍珠棉区域映射
  * - 满框事件处理（通过第二下位机光电传感器触发）
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "zone_manager.h"
#include "sorting_state_machine.h"
#include <string.h>

/* Private variables ---------------------------------------------------------*/
/**
  * @brief  8区域默认配置（静态常量）
  * @note   X轴方向：传送带进入方向左侧为X+，右侧为X- 每个区域都原始点减八是因为中心点的基准是杆 吸附夹爪在中心点前8cm 得补偿下距离
  */
static const ZoneConfig_t zone_defaults[ZONE_TOTAL_COUNT] = {
    /* 左侧区域 (X = +550，传送带进入方向左侧) */
    { -630,  565, 0, ZONE_ID_FOAM_A},  /* 区域1 → 珍珠棉A */
    { -630,  110, 0, ZONE_ID_FOAM_A},  /* 区域2 → 珍珠棉A */
    { -630, -370, 0, ZONE_ID_FOAM_A},  /* 区域3 → 珍珠棉A */
    /* 右侧区域 (X = -550，传送带进入方向右侧) */
    {630,  565, 0, ZONE_ID_FOAM_B},  /* 区域4 → 珍珠棉B */
    {630,  110, 0, ZONE_ID_FOAM_B},  /* 区域5 → 珍珠棉B */
    {630, -370, 0, ZONE_ID_FOAM_B},  /* 区域6 → 珍珠棉B */
    /* 珍珠棉区域 */
    { -630, -810, 0, 0},  /* 珍珠棉A (ID=7，左侧) */
    {630, -810, 0, 0},  /* 珍珠棉B (ID=8，右侧) */
};

/** @brief 运行时区域配置（可修改） */
static ZoneConfig_t zones[ZONE_TOTAL_COUNT];

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化区域管理器
  */
void ZoneManager_Init(void) {
    /* 从默认配置复制 */
    memcpy(zones, zone_defaults, sizeof(zones));
}

/**
  * @brief  获取区域配置
  */
uint8_t ZoneManager_GetZoneConfig(uint8_t zone_id, ZoneConfig_t* config) {
    if (zone_id < 1 || zone_id > ZONE_TOTAL_COUNT || config == NULL) {
        return 1;
    }

    memcpy(config, &zones[zone_id - 1], sizeof(ZoneConfig_t));
    return 0;
}

/**
  * @brief  获取区域中心坐标
  */
uint8_t ZoneManager_GetZonePosition(uint8_t zone_id, int16_t* x, int16_t* y) {
    if (zone_id < 1 || zone_id > ZONE_TOTAL_COUNT) {
        return 1;
    }

    if (x != NULL) {
        *x = zones[zone_id - 1].center_x;
    }
    if (y != NULL) {
        *y = zones[zone_id - 1].center_y;
    }

    return 0;
}

/**
  * @brief  处理区域满框事件(传感器触发入口)
  * @note   第二下位机光电传感器触发后，通过0x77协议调用此函数
  */
void ZoneManager_HandleFullEvent(uint8_t zone_id) {
    /* 第二下位机传感器触发满框信号 */

    /* 保护：只在RUNNING状态处理 */
    if (g_state_machine.sys_state != SYS_STATE_RUNNING) {
        return;
    }

    /* 满框事件的 motor_id/zone_id 只允许 1~8，脏值直接丢弃，别把 0x78 确认链带沟里。 */
    if (zone_id < 1U || zone_id > ZONE_TOTAL_COUNT) {
        return;
    }

    /* 记录触发的motor_id */
    g_state_machine.sensor_triggered_motor_id = zone_id;  /* zone_id即motor_id (1-8) */

    /* 满框后的“完成当前样品并跳过珍珠棉流程”语义要单独挂上下文，
     * 不能只靠 sensor_triggered_motor_id 这种临时事件量硬撑。 */
    SortingStateMachine_ArmZoneFullPauseContext(&g_state_machine, zone_id);

    /* 直接调用暂停函数 */
    SortingStateMachine_Pause(&g_state_machine);

    /* 暂停函数会自动：
     * 1. 检查work_state(TRACK/IDLE/吸附)
     * 2. TRACK：停止运动，清除resume_flags，回滚队列，回零
     * 3. IDLE：停止运动，清除resume_flags，回零
     * 4. 吸附：完成样品再回零
     * 5. 回零完成后上报0xBB
     */

    (void)zone_id;  /* 避免未使用参数警告 */
}

/**
  * @brief  获取对应的珍珠棉区域ID
  */
uint8_t ZoneManager_GetFoamZone(uint8_t zone_id) {
    if (zone_id < 1 || zone_id > ZONE_SAMPLE_COUNT) {
        return 0;
    }

    return zones[zone_id - 1].foam_zone_id;
}

/**
  * @brief  检查区域ID是否有效（样品区域）
  */
uint8_t ZoneManager_IsValidSampleZone(uint8_t zone_id) {
    return (zone_id >= 1 && zone_id <= ZONE_SAMPLE_COUNT) ? 1 : 0;
}

/**
  * @brief  检查区域ID是否有效（珍珠棉区域）
  */
uint8_t ZoneManager_IsValidFoamZone(uint8_t zone_id) {
    return (zone_id == ZONE_ID_FOAM_A || zone_id == ZONE_ID_FOAM_B) ? 1 : 0;
}
