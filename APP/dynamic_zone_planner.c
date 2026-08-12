/**
  ******************************************************************************
  * @file           : dynamic_zone_planner.c
  * @brief          : L型动态区域规划模块实现
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "dynamic_zone_planner.h"
#include <string.h>

/* Private variables ---------------------------------------------------------*/

/** @brief 动态区域规划器实例 */
static DynamicZonePlanner_t planner;

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  查找物料种类是否已存在
  * @param  material_type_id: 物料种类ID
  * @retval MaterialZone_t*: 找到的区域指针，NULL=未找到
  */
static MaterialZone_t* FindMaterialZone(uint8_t material_type_id) {
    for (uint8_t i = 0; i < planner.count; i++) {
        if (planner.zones[i].material_type_id == material_type_id) {
            return &planner.zones[i];
        }
    }
    return NULL;
}

/**
  * @brief  分配新区域（上半部分）
  * @param  length_x: 物料X方向尺寸
  * @param  width_y: 物料Y方向尺寸
  * @param  place_x: 输出放置点X坐标
  * @param  place_y: 输出放置点Y坐标
  * @retval 0=成功, 1=上半部分已满
  */
static uint8_t AllocateUpperZone(
    float length_x,
    float width_y,
    float* place_x,
    float* place_y
) {
    /* 检查是否超出上半部分边界（Y递减方向） */
    if (planner.upper_current_y - width_y < DYNAMIC_ZONE_UPPER_END_Y) {
        return 1;  /* 上半部分已满 */
    }
    
    /* 计算放置点（物料中心） */
    *place_x = DYNAMIC_ZONE_UPPER_START_X + length_x / 2.0f;
    *place_y = planner.upper_current_y - width_y / 2.0f;
    
    /* 更新偏移（Y递减） */
    planner.upper_current_y -= (width_y + DYNAMIC_ZONE_GAP_MM);
    
    return 0;
}

/**
  * @brief  分配新区域（下半部分）
  * @param  length_x: 物料X方向尺寸
  * @param  width_y: 物料Y方向尺寸
  * @param  place_x: 输出放置点X坐标
  * @param  place_y: 输出放置点Y坐标
  * @retval 0=成功, 1=区域已满
  */
static uint8_t AllocateLowerZone(
    float length_x,
    float width_y,
    float* place_x,
    float* place_y
) {
    /* 检查是否超出边界（X递增方向） */
    if (planner.lower_current_x + length_x > DYNAMIC_ZONE_LOWER_END_X) {
        return 1;  /* 区域已满 */
    }
    
    /* 计算放置点（物料中心） */
    *place_x = planner.lower_current_x + length_x / 2.0f;
    *place_y = DYNAMIC_ZONE_LOWER_START_Y + width_y / 2.0f;
    
    /* 更新偏移（X递增） */
    planner.lower_current_x += (length_x + DYNAMIC_ZONE_GAP_MM);
    
    return 0;
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化动态区域规划器
  * @note   在系统初始化时调用一次
  */
void DynamicZonePlanner_Init(void) {
    memset(&planner, 0, sizeof(planner));
    planner.upper_current_y = DYNAMIC_ZONE_UPPER_START_Y;
    planner.lower_current_x = DYNAMIC_ZONE_LOWER_START_X;
}

/**
  * @brief  获取或分配物料区域
  * @param  material_type_id: 物料种类ID
  * @param  length_x: 物料X方向尺寸 (mm)
  * @param  width_y: 物料Y方向尺寸 (mm)
  * @param  place_x: 输出放置点X坐标
  * @param  place_y: 输出放置点Y坐标
  * @retval DynamicZoneResult_t
  */
DynamicZoneResult_t DynamicZonePlanner_GetOrAllocate(
    uint8_t material_type_id,
    float length_x,
    float width_y,
    float* place_x,
    float* place_y
) {
    if (place_x == NULL || place_y == NULL) {
        return DYNAMIC_ZONE_INVALID_PARAM;
    }
    
    if (length_x <= 0.0f || width_y <= 0.0f) {
        return DYNAMIC_ZONE_INVALID_PARAM;
    }
    
    /* 查找是否已存在 */
    MaterialZone_t* existing = FindMaterialZone(material_type_id);
    if (existing != NULL) {
        *place_x = existing->place_x;
        *place_y = existing->place_y;
        return DYNAMIC_ZONE_OK;
    }
    
    /* 检查区域表是否已满 */
    if (planner.count >= DYNAMIC_ZONE_MAX_TYPES) {
        return DYNAMIC_ZONE_FULL;
    }
    
    /* 分配新区域：按物料尺寸选区
     * X长度 >= Y长度 -> 区域1（上半部分，沿Y递减方向排列）
     * Y长度 >  X长度 -> 区域2（下半部分，沿X递增方向排列）
     * 各区域均从自身起点开始依次往后摆放 */
    uint8_t result;
    uint8_t in_lower = 0;
    MaterialZone_t* new_zone = &planner.zones[planner.count];
    
    if (length_x >= width_y) {
        /* X方向更长，放入区域1（上半部分，Y递减） */
        in_lower = 0;
        result = AllocateUpperZone(length_x, width_y, place_x, place_y);
    } else {
        /* Y方向更长，放入区域2（下半部分，X递增） */
        in_lower = 1;
        result = AllocateLowerZone(length_x, width_y, place_x, place_y);
    }
    
    if (result != 0) {
        return DYNAMIC_ZONE_FULL;
    }
    
    /* 记录新区域 */
    new_zone->material_type_id = material_type_id;
    new_zone->length_x = length_x;
    new_zone->width_y = width_y;
    new_zone->place_x = *place_x;
    new_zone->place_y = *place_y;
    new_zone->zone_index = planner.count + 1;
    new_zone->in_lower_part = in_lower;
    
    planner.count++;
    
    return DYNAMIC_ZONE_OK;
}

/**
  * @brief  重置动态区域规划器
  * @note   清空所有已分配的区域，重新开始规划
  */
void DynamicZonePlanner_Reset(void) {
    DynamicZonePlanner_Init();
}

/**
  * @brief  获取当前已分配的物料种类数
  * @retval 物料种类数
  */
uint8_t DynamicZonePlanner_GetCount(void) {
    return planner.count;
}

/**
  * @brief  获取指定物料种类的区域信息
  * @param  material_type_id: 物料种类ID
  * @param  zone: 输出区域信息指针
  * @retval 0=成功, 1=未找到
  */
uint8_t DynamicZonePlanner_GetZoneInfo(uint8_t material_type_id, MaterialZone_t* zone) {
    if (zone == NULL) {
        return 1;
    }
    
    MaterialZone_t* found = FindMaterialZone(material_type_id);
    if (found == NULL) {
        return 1;
    }
    
    memcpy(zone, found, sizeof(MaterialZone_t));
    return 0;
}
