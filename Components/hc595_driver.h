/**
  ******************************************************************************
  * @file           : hc595_driver.h
  * @brief          : 74HC595驱动层接口
  * @note           : 支持4路独立控制器，每路最多4片级联
  ******************************************************************************
  */

#ifndef __HC595_DRIVER_H
#define __HC595_DRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

/**
  * @brief  74HC595控制器枚举
  * @note   4路独立控制器，对应4组DS/SCK/RCK引脚
  */
typedef enum {
    HC595_LINE1_Y = 0,  /**< Line1 Y轴控制器 (DS1/SCK1/RCK1) */
    HC595_LINE1_Z,      /**< Line1 Z轴控制器 (DS2/SCK2/RCK2) */
    HC595_LINE2_Y,      /**< Line2 Y轴控制器 (DS3/SCK3/RCK3) */
    HC595_LINE2_Z,      /**< Line2 Z轴控制器 (DS4/SCK4/RCK4) */
    HC595_MAX_CONTROLLERS
} HC595_Controller_t;

/**
  * @brief  74HC595引脚组结构
  * @note   每个控制器对应一组DS/SCK/RCK引脚
  */
typedef struct {
    GPIO_TypeDef* DS_Port;    /**< 数据串行输入端口 */
    uint16_t      DS_Pin;     /**< 数据串行输入引脚 */
    GPIO_TypeDef* SCK_Port;   /**< 移位时钟端口 */
    uint16_t      SCK_Pin;    /**< 移位时钟引脚 */
    GPIO_TypeDef* RCK_Port;   /**< 锁存时钟端口 */
    uint16_t      RCK_Pin;    /**< 锁存时钟引脚 */
} HC595_PinGroup_t;

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化所有74HC595控制器
  * @note   配置GPIO为推挽输出，使能时钟，写入全0安全态
  * @retval 无
  */
void HC595_Init(void);

/**
  * @brief  向级联的74HC595芯片写入数据
  * @param  controller: 控制器ID (HC595_LINE1_Y ~ HC595_LINE2_Z)
  * @param  data: 数据数组指针 (data[0]=第1片, data[1]=第2片, ...)
  * @param  chip_count: 级联芯片数量 (1-4)
  * @note   级联发送顺序：从最后一片开始发送（先发送的数据会被推到最后一片）
  * @note   MSB优先发送，每位数据通过SCK上升沿捕获，RCK上升沿锁存输出
  * @retval 无
  */
void HC595_WriteChain(HC595_Controller_t controller, const uint8_t* data, uint8_t chip_count);

/**
  * @brief  获取控制器对应的引脚组
  * @param  controller: 控制器ID
  * @retval 引脚组指针（静态常量）
  */
const HC595_PinGroup_t* HC595_GetPinGroup(HC595_Controller_t controller);

#ifdef __cplusplus
}
#endif

#endif /* __HC595_DRIVER_H */
