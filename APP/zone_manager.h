/**
  ******************************************************************************
  * @file           : zone_manager.h
  * @brief          : 区域管理模块头文件
  ******************************************************************************
  * @attention
  *
  * 本模块管理分拣区域（6样品区 + 1珍珠棉区，ID=8预留）：
  * - 区域坐标配置（一个 zone_id 对应一个固定放置点，动态规划已移除）
  * - 珍珠棉区域映射（每臂 6 个样品区共用本臂唯一棉区 ID=7）
  * - 满框事件处理入口（旧暂停链已废弃，当前满框语义是「接着抓」）
  *
  * 区域坐标（机台系，mm，与 zone_manager.c 数组一致）：
  *   区域1 (660, 0)     区域2 (660, 500)     区域3 (660, 760)
  *   区域4 (960, 0)     区域5 (960, 410)     区域6 (960, 760)
  *   珍珠棉 (660, 250)   ID=7
  *
  *   注：2026-10-20 区域2 与珍珠棉坐标互换（原区域2=660,250；原珍珠棉=660,760），
  *       随后区域2 与区域3 坐标互换（区域2=660,500；区域3=660,760）。
  *
  ******************************************************************************
  */
/* zone_manager 很薄，只承担「区域配置」这一层：
 * - 按臂维护各 8 个区域的中心点与珍珠棉映射（编译期常量表 + 运行时副本）
 * - 提供 (arm, zone_id) 复合寻址接口，编号空间仍是本臂本地 1~8
 * 满框暂停/跳棉是随第二下位机一起拆掉的旧链，本模块不再翻译任何暂停动作。 */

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
  * @brief  获取指定臂的区域配置
  * @param  arm: 机械臂编号 0=臂1 / 1=臂2
  * @param  zone_id: 本臂区域ID (1-8)
  * @param  config: 输出区域配置指针
  * @retval 0=成功, 1=arm 越界或区域ID无效
  */
uint8_t ZoneManager_GetZoneConfig(uint8_t arm, uint8_t zone_id, ZoneConfig_t* config);

/**
  * @brief  获取指定臂的区域中心坐标
  * @param  arm: 机械臂编号 0=臂1 / 1=臂2
  * @param  zone_id: 本臂区域ID (1-8)
  * @param  x: 输出X坐标指针 (float, mm，机台系)
  * @param  y: 输出Y坐标指针 (float, mm，机台系)
  * @retval 0=成功, 1=arm 越界或区域ID无效
  */
uint8_t ZoneManager_GetZonePosition(uint8_t arm, uint8_t zone_id, float* x, float* y);

/**
  * @brief  [已废弃] 旧 0x77 侧链的满框暂停入口，保留带 arm 的签名
  *
  * @note   四代机当前满框语义是「接着抓」：PLACE 复测堆高 ≤ 本臂 `g_zcfg[].stack_alarm_mm`
  *         只触发红灯/蜂鸣 60s 窗口 + 0xFE 事件上报，**不暂停、不回零、不跳棉**。
  *         暂停/跳棉/回零/0xBB 是随第二下位机一起拆掉的旧链，本函数全工程无调用点。
  *         保留签名仅为兼容旧接口与满足按臂寻址（S9.6），不要在业务链里调用。
  *
  * @param  arm: 触发臂 0=臂1 / 1=臂2（保留参数，当前未使用）
  * @param  zone_id: 满框区域ID（保留参数，当前未使用）
  * @retval 无
  */
void ZoneManager_HandleFullEvent(uint8_t arm, uint8_t zone_id);

/**
  * @brief  获取指定臂某样品区对应的海绵膜区域ID
  * @param  arm: 机械臂编号 0=臂1 / 1=臂2
  * @param  zone_id: 样品区域ID (1-6)
  * @retval 本臂海绵膜区域ID (7)，arm 越界或区域无效返回 0
  */
uint8_t ZoneManager_GetFoamZone(uint8_t arm, uint8_t zone_id);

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
