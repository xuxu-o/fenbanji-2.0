/**
  ******************************************************************************
  * @file           : dynamic_zone_planner.h
  * @brief          : 动态区域规划模块
  ******************************************************************************
  * @attention
  *
  * 本模块实现基于物料尺寸的动态区域规划：
  * - 按物料尺寸选区：X长度 >= Y长度 的物料放区域1（上半部分，沿Y递减排列），
  *   Y长度 > X长度 的物料放区域2（下半部分，沿X递增排列）
  * - 各区域均从自身起点开始依次往后摆放
  * - 新物料自动分配区域，已知物料复用已有区域
  * - 珍珠棉固定在拐角处，不在本模块管理范围内
  *
  * 布局示意图：
  *                    
  *   区域2起点 → ┌──┬──┬──┬──┐
  *   (-548,752)  │1 │2 │3 │4 │  ← 区域2: X递增方向 →
  *               └──┴──┴──┴──┘
  *               区域2终点 END_X=277
  *
  *        ┌────────┐
  *        │珍珠棉  │  ← 拐角固定 (-648, 752)
  *        │(固定)  │
  *        └────────┘
  *   └────────────┘  ← 区域1起点 START_Y=605
  *   │  物料1      │
  *   ├────────────┤
  *   │  物料2      │  ← 区域1: Y递减方向 ↓
  *   ├────────────┤
  *   │  物料3      │
  *   ├────────────┤  ← 区域1终点 END_Y=-68
  *
  ******************************************************************************
  */

#ifndef __DYNAMIC_ZONE_PLANNER_H__
#define __DYNAMIC_ZONE_PLANNER_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/

/**
  * @brief  动态区域规划配置参数
  * @note   以下坐标值需要根据实际机器尺寸修改
  */
#define DYNAMIC_ZONE_MAX_TYPES      10U     /**< 最多支持的物料种类数 */
#define DYNAMIC_ZONE_GAP_MM         5.0f    /**< 区域间隔 (mm) */

/* 上半部分配置（沿Y方向排列，Y递减） */
#define DYNAMIC_ZONE_UPPER_START_X  (-648.0f)  /**< 上半部分起始点X */
#define DYNAMIC_ZONE_UPPER_START_Y  (605.0f)   /**< 上半部分起始点Y (区域顶部边缘) */
#define DYNAMIC_ZONE_UPPER_END_Y    (-68.0f)   /**< 上半部分结束Y (最远可放置边界) */

/* 下半部分配置（沿X方向排列，X递增） */
#define DYNAMIC_ZONE_LOWER_START_X  (-548.0f)  /**< 下半部分起始点X (区域左边缘) */
#define DYNAMIC_ZONE_LOWER_START_Y  (752.0f)   /**< 下半部分起始点Y */
#define DYNAMIC_ZONE_LOWER_END_X    (277.0f)   /**< 下半部分结束X (最远可放置边界) */

/* 珍珠棉固定位置（拐角处） */
#define FOAM_ZONE_X                 (-648.0f)  /**< 珍珠棉放置点X坐标 */
#define FOAM_ZONE_Y                 (752.0f)   /**< 珍珠棉放置点Y坐标 */

/* Exported types ------------------------------------------------------------*/

/**
  * @brief  物料区域记录
  */
typedef struct {
    uint8_t  material_type_id;    /**< 物料种类ID (上位机发送) */
    float    length_x;            /**< X方向尺寸 (mm) */
    float    width_y;             /**< Y方向尺寸 (mm) */
    float    place_x;             /**< 放置点X坐标 (物料中心) */
    float    place_y;             /**< 放置点Y坐标 (物料中心) */
    uint8_t  zone_index;          /**< 区域编号 (1-based) */
    uint8_t  in_lower_part;       /**< 0=上半部分, 1=下半部分 */
} MaterialZone_t;

/**
  * @brief  动态区域管理器状态
  */
typedef struct {
    MaterialZone_t zones[DYNAMIC_ZONE_MAX_TYPES];  /**< 物料区域表 */
    uint8_t        count;                          /**< 当前已知种类数 */
    
    /* 上半部分状态 */
    float upper_current_y;                         /**< 当前排列偏移Y */
    
    /* 下半部分状态 */
    float lower_current_x;                         /**< 当前排列偏移X */
} DynamicZonePlanner_t;

/**
  * @brief  区域分配结果
  */
typedef enum {
    DYNAMIC_ZONE_OK = 0,              /**< 成功 */
    DYNAMIC_ZONE_FULL = 1,            /**< 区域已满 */
    DYNAMIC_ZONE_INVALID_PARAM = 2    /**< 参数无效 */
} DynamicZoneResult_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief  初始化动态区域规划器
  * @note   在系统初始化时调用一次
  * @retval 无
  */
void DynamicZonePlanner_Init(void);

/**
  * @brief  获取或分配物料区域
  * @param  material_type_id: 物料种类ID (上位机发送的zone_id)
  * @param  length_x: 物料X方向尺寸 (mm)
  * @param  width_y: 物料Y方向尺寸 (mm)
  * @param  place_x: 输出放置点X坐标 (物料中心)
  * @param  place_y: 输出放置点Y坐标 (物料中心)
  * @retval DynamicZoneResult_t: 分配结果
  * @note   如果物料种类已存在，直接返回已有坐标
  * @note   如果是新物料，自动分配新区域并返回坐标
  */
DynamicZoneResult_t DynamicZonePlanner_GetOrAllocate(
    uint8_t material_type_id,
    float length_x,
    float width_y,
    float* place_x,
    float* place_y
);

/**
  * @brief  重置动态区域规划器
  * @note   清空所有已分配的区域，重新开始规划
  * @retval 无
  */
void DynamicZonePlanner_Reset(void);

/**
  * @brief  获取当前已分配的物料种类数
  * @retval 物料种类数
  */
uint8_t DynamicZonePlanner_GetCount(void);

/**
  * @brief  获取指定物料种类的区域信息
  * @param  material_type_id: 物料种类ID
  * @param  zone: 输出区域信息指针
  * @retval 0=成功, 1=未找到
  */
uint8_t DynamicZonePlanner_GetZoneInfo(uint8_t material_type_id, MaterialZone_t* zone);

#ifdef __cplusplus
}
#endif

#endif /* __DYNAMIC_ZONE_PLANNER_H__ */
