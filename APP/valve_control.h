/**
  ******************************************************************************
  * @file           : valve_control.h
  * @brief          : 电磁阀控制层接口
  * @note           : 基于74HC595驱动层实现Y轴和Z轴电磁阀控制
  ******************************************************************************
  */

#ifndef __VALVE_CONTROL_H
#define __VALVE_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>


/* Exported types ------------------------------------------------------------*/

/**
  * @brief  电磁阀轴枚举
  */
typedef enum {
    VALVE_AXIS_Y = 0,  /**< Y轴电磁阀（4个，固定控制） */
    VALVE_AXIS_Z       /**< Z轴电磁阀（32个，动态控制） */
} ValveAxis_t;

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化电磁阀控制系统
  * @note   内部调用HC595_Init()初始化硬件，写入全0安全态
  * @retval 无
  */
void Valve_Init(void);

/**
  * @brief  设置Y轴电磁阀状态（原子操作）
  * @param  line_id: 线路ID（1或2）
  * @param  y_mask: Y轴掩码（通常为0x0F）
  * @retval 无
  */
void Valve_SetYAxisMask(uint8_t line_id, uint8_t y_mask);

/**
  * @brief  设置Z轴电磁阀状态（原子操作）
  * @param  line_id: 线路ID（1或2）
  * @param  z_mask: Z轴掩码（32位）
  * @retval 无
  */
void Valve_SetZAxisMask(uint8_t line_id, uint32_t z_mask);

/**
  * @brief  吸附样品（组合操作）
  * @param  line_id: 线路ID（1或2）
  * @param  z_mask: Z轴掩码（由调用者提供）
  * @note   Y轴固定0x0F，Z轴使用传入掩码
  * @retval 无
  */
void Valve_GripSamples(uint8_t line_id, uint32_t z_mask);

/**
  * @brief  释放所有样品（STATE_RELEASE状态调用）
  * @param  line_id: 线路ID（1或2）
  * @note   关闭Y轴和Z轴所有电磁阀
  * @retval 无
  */
void Valve_ReleaseAll(uint8_t line_id);

/**
  * @brief  分批释放样品（满筐分批场景）
  * @param  line_id: 线路ID（1或2）
  * @param  z_mask: Z轴电磁阀掩码（bit0=序号1, bit1=序号2, ...）
  * @note   Y轴保持关闭，Z轴根据掩码关闭对应电磁阀（释放=关闭）
  * @retval 无
  */
void Valve_ReleaseBatch(uint8_t line_id, uint32_t z_mask);

/**
  * @brief  获取电磁阀状态（调试用）
  * @param  line_id: 线路ID（1或2）
  * @param  axis: 轴类型（Y或Z）
  * @param  state: 状态缓冲区指针（Y轴1字节，Z轴4字节）
  * @note   读取内部状态缓存，不访问硬件
  * @retval 无
  */
void Valve_GetState(uint8_t line_id, ValveAxis_t axis, uint8_t* state);

#ifdef __cplusplus
}
#endif

#endif /* __VALVE_CONTROL_H */
