/**
  ******************************************************************************
  * @file           : zone_manager.h
  * @brief          : 区域管理模块头文件
  ******************************************************************************
  * @attention
  *
  * 本模块管理8个分拣区域（6样品区 + 2海绵膜区）：
  * - 区域坐标配置
  * - 海绵膜区域映射
  * - 满框事件处理（通过第二下位机光电传感器触发）
  *
  * 区域布局：
  *   左侧(X=+550)        右侧(X=-550)
  *   ┌───┐               ┌───┐
  *   │ 1 │ Y=+825        │ 4 │
  *   ├───┤               ├───┤
  *   │ 2 │ Y=+275        │ 5 │
  *   ├───┤               ├───┤
  *   │ 3 │ Y=-275        │ 6 │
  *   ├───┤               ├───┤
  *   │膜A│ Y=-825        │膜B│
  *   └───┘               └───┘
  *
  ******************************************************************************
  */
/* zone_manager 很薄，但它承担的是“区域语义”这一层：
 * - 维护区域中心点和珍珠棉映射
 * - 把 rival_protocol 传回来的 motor_id/zone_id 翻译成状态机暂停动作
 * 所以它更像配置和语义桥，不是复杂业务状态机。 */

#ifndef __ZONE_MANAGER_H__
#define __ZONE_MANAGER_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "production_types.h"

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief  初始化区域管理器
  * @retval 无
  */
void ZoneManager_Init(void);

/**
  * @brief  获取区域配置
  * @param  zone_id: 区域ID (1-8)
  * @param  config: 输出区域配置指针
  * @retval 0=成功, 1=无效区域ID
  */
uint8_t ZoneManager_GetZoneConfig(uint8_t zone_id, ZoneConfig_t* config);

/**
  * @brief  获取区域中心坐标
  * @param  zone_id: 区域ID (1-8)
  * @param  x: 输出X坐标指针
  * @param  y: 输出Y坐标指针
  * @retval 0=成功, 1=无效区域ID
  */
uint8_t ZoneManager_GetZonePosition(uint8_t zone_id, int16_t* x, int16_t* y);

/**
  * @brief  处理区域满框事件（传感器触发入口）
  *
  * @note   工作流程：
  * @note   1. 第二下位机光电传感器检测到满框 (sensor.c)
  * @note   2. 第二下位机发送0x77传感器触发 (protocol.c)
  * @note   3. 主控收到0x77后调用此函数 (main.c:306)
  * @note   4. 内部调用SortingStateMachine_Pause()触发暂停
  * @note   5. 状态机自动回零后上报0xBB暂停状态
  * @note   6. 上位机收到0xBB后暂停UI
  *
  * @param  zone_id: 满框区域ID (1-8，对应motor_id)
  * @retval 无
  */
void ZoneManager_HandleFullEvent(uint8_t zone_id);

/**
  * @brief  获取对应的海绵膜区域ID
  * @param  zone_id: 样品区域ID (1-6)
  * @retval 海绵膜区域ID (7或8)，无效区域返回0
  */
uint8_t ZoneManager_GetFoamZone(uint8_t zone_id);

/**
  * @brief  检查区域ID是否有效（样品区域）
  * @param  zone_id: 区域ID
  * @retval 1=有效, 0=无效
  */
uint8_t ZoneManager_IsValidSampleZone(uint8_t zone_id);

/**
  * @brief  检查区域ID是否有效（海绵膜区域）
  * @param  zone_id: 区域ID
  * @retval 1=有效, 0=无效
  */
uint8_t ZoneManager_IsValidFoamZone(uint8_t zone_id);

#ifdef __cplusplus
}
#endif

#endif /* __ZONE_MANAGER_H__ */
