/**
  ******************************************************************************
  * @file           : position_storage.h
  * @brief          : 位置掉电保存模块头文件
  ******************************************************************************
  * @attention
  *
  * 本模块实现XYZ轴位置的掉电保存功能：
  * - 位置数据存储到Flash
  * - 上电时加载位置数据
  * - CRC校验确保数据完整性
  * - 回零检测
  *
  * 存储位置：使用STM32H7内部Flash Bank1 Sector7 (0x080E0000)
  *
  ******************************************************************************
  */
/* position_storage 是“掉电后尽量记住上次软件坐标”的辅助模块，
 * 不是当前 XY/Z 参考闭环里的正式真值来源。
 * 也就是说：
 * - Flash 里存的是软件账本
 * - 正式生产恢复仍应以参考点/HOMING 收口为准
 * 别把它误当成绝对位置闭环。 */

#ifndef __POSITION_STORAGE_H__
#define __POSITION_STORAGE_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

/* Exported constants --------------------------------------------------------*/

/** @brief 位置存储魔数 */
#define POSITION_STORAGE_MAGIC      0xDEADBEEF

/** @brief 位置存储版本 */
#define POSITION_STORAGE_VERSION    0x0001

/* Exported types ------------------------------------------------------------*/

/**
  * @brief  位置存储结构（存入Flash）
  */
typedef struct {
    uint32_t magic;               /**< 魔数校验 (POSITION_STORAGE_MAGIC) */
    uint16_t version;             /**< 数据版本 */
    uint16_t reserved;            /**< 保留字段 */
    float position_x;             /**< X轴位置 (mm) */
    float position_y;             /**< Y轴位置 (mm) */
    float position_z;             /**< Z轴位置 (mm) */
    uint32_t save_count;          /**< 保存次数计数 */
    uint32_t timestamp;           /**< 保存时间戳 (tick) */
    uint32_t crc;                 /**< CRC32校验 */
    uint32_t pad[8];              /**< 填充至64字节，满足H7 Flash Word对齐要求 */
} PositionStorage_t;

/**
  * @brief  位置存储状态枚举
  */
typedef enum {
    POS_STORAGE_OK = 0,           /**< 操作成功 */
    POS_STORAGE_INVALID,          /**< 数据无效（魔数或CRC错误） */
    POS_STORAGE_OUT_OF_RANGE,     /**< 位置超出有效范围 */
    POS_STORAGE_FLASH_ERROR,      /**< Flash操作错误 */
    POS_STORAGE_NOT_INITIALIZED   /**< 未初始化 */
} PositionStorageStatus_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief  初始化位置存储模块
  * @retval PositionStorageStatus_t
  */
PositionStorageStatus_t PositionStorage_Init(void);

/**
  * @brief  保存当前位置到Flash
  * @param  x: X轴位置 (mm)
  * @param  y: Y轴位置 (mm)
  * @param  z: Z轴位置 (mm)
  * @retval PositionStorageStatus_t
  */
PositionStorageStatus_t PositionStorage_Save(float x, float y, float z);

/**
  * @brief  从Flash加载位置
  * @param  x: 输出X轴位置指针 (mm)
  * @param  y: 输出Y轴位置指针 (mm)
  * @param  z: 输出Z轴位置指针 (mm)
  * @retval PositionStorageStatus_t
  */
PositionStorageStatus_t PositionStorage_Load(float* x, float* y, float* z);

/**
  * @brief  检查是否需要回零
  * @retval 1=需要回零（数据无效或位置异常），0=位置有效
  * @note   这里只基于 Flash 缓存合法性判断，不代表现场机械位置就一定可信。
  */
uint8_t PositionStorage_NeedHoming(void);

/**
  * @brief  清除存储的位置（回零后调用）
  * @retval PositionStorageStatus_t
  */
PositionStorageStatus_t PositionStorage_Clear(void);

/**
  * @brief  获取保存次数
  * @retval 保存次数
  */
uint32_t PositionStorage_GetSaveCount(void);

/**
  * @brief  检查位置是否在有效范围内
  * @param  x: X轴位置 (mm)
  * @param  y: Y轴位置 (mm)
  * @param  z: Z轴位置 (mm)
  * @retval 1=有效，0=无效
  */
uint8_t PositionStorage_IsValidPosition(float x, float y, float z);

/**
  * @brief  获取上次保存的时间戳
  * @retval 时间戳 (tick)
  */
uint32_t PositionStorage_GetLastSaveTimestamp(void);

#ifdef __cplusplus
}
#endif

#endif /* __POSITION_STORAGE_H__ */
