/**
  ******************************************************************************
  * @file           : zone_manager.c
  * @brief          : 区域管理模块实现
  ******************************************************************************
  * @attention
  *
  * 本模块按臂各管理 8 个分拣区域（6 样品区 + 1 珍珠棉区 + 1 预留）：
  * - 区域坐标配置（(arm, zone_id) 复合寻址，两臂各有本地 1~8）
  * - 珍珠棉区域映射（每臂唯一棉区 ID=7）
  * - 满框事件处理入口（旧暂停链已废弃，当前满框语义是「接着抓」）
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "zone_manager.h"
#include "sorting_state_machine.h"
#include <string.h>

/* Private variables ---------------------------------------------------------*/
/**
  * @brief  双臂各 8 区域默认配置（静态常量）
  * @note   动态区域规划已移除：一个 (arm, zone_id) 对应一个固定放置点，
  *         坐标为机台坐标系（与回零后 CORNER_HOME_OFFSET 偏移同系）。
  *         2026-11-16 区域规划定稿：每臂 5 个物料区(1~5) + 1 个珍珠棉区(ID=6)，
  *         区7 空洞、区8 预留（编号空间与 motor_id 1~8 兼容保留，不扩到 12）。
  *         坐标（2026-11-22 修订）：900 列 x 2 (Y 800/0) + 1200 列 x 3 (Y 800/400/0)，
  *         棉区 (900,400)；臂2 X 取负镜像（−900 / −1200）。
  *         ⚠️ 2026-11-21 曾把 区1/区2、区3/区5 的 Y 对调（区1 为 Y=800、区2 为 Y=0），
  *            上位机/视觉按区号下发的 0x61 板型必须与本区号↔Y 关系一致，否则横竖板装错。
  *         🔴 2026-11-22 开闸②后整体外移 320mm（580/880 → 900/1200）：原值 580/880 实为
  *            "闸②关闭时的账本读数"（点动填入），并非机台系；而 b_x=±320 是按视觉口径
  *            (camera_x) 反求的，两套尺差 320 ⇒ 开闸后落点整体偏内 320mm。
  *            外移后换算账本值恢复为 900 列 → 臂1 +580 / 臂2 −580、
  *            1200 列 → 臂1 +880 / 臂2 −880，与开闸前的下发值逐字相同（即已验证过的那些值）。
  *         ⚠️ 本表必须是**机台系**：抓取路径(intercept_x=视觉口径)与闸③互锁(算物理间距)
  *            都按机台系理解，表值若回退成账本系会同时错这两处。Y 不受影响（b_y=0、s_y=+1）。
  */
static const ZoneConfig_t zone_defaults[ARM_COUNT][ZONE_TOTAL_COUNT] = {
    {   /* 臂1（机台系 +X） */
        { 900.0f, 800.0f, 0, ZONE_ID_FOAM_A},  /* 区域1  账本 +580 */
        { 900.0f,   0.0f, 0, ZONE_ID_FOAM_A},  /* 区域2  账本 +580 */
        {1200.0f, 800.0f, 0, ZONE_ID_FOAM_A},  /* 区域3  账本 +880 */
        {1200.0f, 400.0f, 0, ZONE_ID_FOAM_A},  /* 区域4  账本 +880 */
        {1200.0f,   0.0f, 0, ZONE_ID_FOAM_A},  /* 区域5  账本 +880 */
        { 900.0f, 400.0f, 0, 0},               /* 珍珠棉 (ID=6) 横放  账本 +580 */
        {   0.0f,   0.0f, 0, 0},               /* ID=7 空洞（保留位置，不参与换算） */
        {   0.0f,   0.0f, 0, 0},               /* ID=8 预留未使用 */
    },
    {   /* 臂2（机台系 −X，镜像） */
        {-900.0f, 800.0f, 0, ZONE_ID_FOAM_A},  /* 区域1  账本 −580 */
        {-900.0f,   0.0f, 0, ZONE_ID_FOAM_A},  /* 区域2  账本 −580 */
        {-1200.0f, 800.0f, 0, ZONE_ID_FOAM_A},  /* 区域3  账本 −880 */
        {-1200.0f, 400.0f, 0, ZONE_ID_FOAM_A},  /* 区域4  账本 −880 */
        {-1200.0f,   0.0f, 0, ZONE_ID_FOAM_A},  /* 区域5  账本 −880 */
        {-900.0f, 400.0f, 0, 0},               /* 珍珠棉 (ID=6) 横放  账本 −580 */
        {   0.0f,   0.0f, 0, 0},               /* ID=7 空洞（保留位置） */
        {   0.0f,   0.0f, 0, 0},               /* ID=8 预留未使用 */
    },
};

/** @brief 运行时区域配置（可修改，按臂隔离） */
static ZoneConfig_t zones[ARM_COUNT][ZONE_TOTAL_COUNT];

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
uint8_t ZoneManager_GetZoneConfig(uint8_t arm, uint8_t zone_id, ZoneConfig_t* config) {
    if (arm >= ARM_COUNT || zone_id < 1 || zone_id > ZONE_TOTAL_COUNT || config == NULL) {
        return 1;
    }

    memcpy(config, &zones[arm][zone_id - 1], sizeof(ZoneConfig_t));
    return 0;
}

/**
  * @brief  获取区域中心坐标
  */
uint8_t ZoneManager_GetZonePosition(uint8_t arm, uint8_t zone_id, float* x, float* y) {
    if (arm >= ARM_COUNT || zone_id < 1 || zone_id > ZONE_TOTAL_COUNT) {
        return 1;
    }

    if (x != NULL) {
        *x = zones[arm][zone_id - 1].center_x;
    }
    if (y != NULL) {
        *y = zones[arm][zone_id - 1].center_y;
    }

    return 0;
}

/**
  * @brief  [已废弃] 旧 0x77 侧链的满框暂停入口
  * @note   四代机当前满框语义是「接着抓」：PLACE 复测堆高 ≤ 阈值只触发
  *         红灯/蜂鸣 60s 窗口 + 0xFE 事件上报，**不暂停、不回零、不跳棉**。
  *         暂停/跳棉/回零/0xBB 是随第二下位机一起拆掉的旧链，本函数全工程无调用点；
  *         保留带 arm 的签名仅为兼容旧接口与满足按臂寻址（S9.6），勿接入生产链。
  */
void ZoneManager_HandleFullEvent(uint8_t arm, uint8_t zone_id) {
    (void)arm;
    (void)zone_id;
    /* 刻意不实现：接回去会把「满框后接着抓」改成「满框后暂停回零」。 */
}

/**
  * @brief  获取对应的珍珠棉区域ID
  */
uint8_t ZoneManager_GetFoamZone(uint8_t arm, uint8_t zone_id) {
    if (arm >= ARM_COUNT || zone_id < 1 || zone_id > ZONE_SAMPLE_COUNT) {
        return 0;
    }

    return zones[arm][zone_id - 1].foam_zone_id;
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
    return (zone_id == ZONE_ID_FOAM_A) ? 1 : 0;
}
