/**
  ******************************************************************************
  * @file           : position_storage.c
  * @brief          : 位置掉电保存模块实现
  ******************************************************************************
  * @attention
  *
  * 本模块实现XYZ轴位置的掉电保存功能：
  * - 位置数据存储到Flash
  * - 上电时加载位置数据
  * - CRC校验确保数据完整性
  *
  * STM32H743 Flash布局：
  * - Bank1 Sector7: 0x080E0000 - 0x080FFFFF (128KB) - 用于位置存储
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "position_storage.h"
#include "motor.h"
#include "stm32h7xx_hal.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include <string.h>

/* Private defines -----------------------------------------------------------*/

/** @brief Flash存储地址（使用Bank1 Sector7的起始地址） */
#define POSITION_STORAGE_ADDRESS    0x080E0000

/** @brief Flash扇区号 */
#define POSITION_STORAGE_SECTOR     FLASH_SECTOR_7

/** @brief Flash Bank */
#define POSITION_STORAGE_BANK       FLASH_BANK_1

/* Private variables ---------------------------------------------------------*/

/** @brief 缓存的位置数据 */
static PositionStorage_t cached_data;

/** @brief 初始化标志 */
static uint8_t initialized = 0;

/* Private function prototypes -----------------------------------------------*/
static uint32_t CalculateCRC32(const uint8_t* data, uint32_t length);
static PositionStorageStatus_t FlashEraseSector(void);
static PositionStorageStatus_t FlashWriteData(const PositionStorage_t* data);
static void FlashReadData(PositionStorage_t* data);

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化位置存储模块
  * @note   初始化只做“读取 + 校验 + 缓存”，不在这里自动改电机当前位置。
  */
PositionStorageStatus_t PositionStorage_Init(void) {
    /* 从Flash读取数据 */
    FlashReadData(&cached_data);

    /* 验证魔数 */
    if (cached_data.magic != POSITION_STORAGE_MAGIC) {
        /* 数据无效，清空缓存 */
        memset(&cached_data, 0, sizeof(cached_data));
        initialized = 1;
        return POS_STORAGE_INVALID;
    }

    /* 验证CRC */
    uint32_t calc_crc = CalculateCRC32((uint8_t*)&cached_data,
                                        sizeof(PositionStorage_t) - sizeof(uint32_t));
    if (calc_crc != cached_data.crc) {
        /* CRC错误，清空缓存 */
        memset(&cached_data, 0, sizeof(cached_data));
        initialized = 1;
        return POS_STORAGE_INVALID;
    }

    /* 验证位置范围 */
    if (!PositionStorage_IsValidPosition(cached_data.position_x,
                                          cached_data.position_y,
                                          cached_data.position_z)) {
        initialized = 1;
        return POS_STORAGE_OUT_OF_RANGE;
    }

    initialized = 1;
    return POS_STORAGE_OK;
}

/**
  * @brief  保存当前位置到Flash
  * @note   保存的是当前软件坐标账本，不是带参考确认的物理闭环真值。
  */
PositionStorageStatus_t PositionStorage_Save(float x, float y, float z) {
    if (!initialized) {
        return POS_STORAGE_NOT_INITIALIZED;
    }

    /* 验证位置范围 */
    if (!PositionStorage_IsValidPosition(x, y, z)) {
        return POS_STORAGE_OUT_OF_RANGE;
    }

    /* 准备数据 */
    PositionStorage_t new_data;
    new_data.magic = POSITION_STORAGE_MAGIC;
    new_data.version = POSITION_STORAGE_VERSION;
    new_data.reserved = 0;
    memset(new_data.pad, 0, sizeof(new_data.pad));  /* 填充清零，保证CRC确定性 */
    new_data.position_x = x;
    new_data.position_y = y;
    new_data.position_z = z;
    new_data.save_count = cached_data.save_count + 1;
    new_data.timestamp = osKernelGetTickCount();

    /* 计算CRC（不包含CRC字段本身） */
    new_data.crc = CalculateCRC32((uint8_t*)&new_data,
                                   sizeof(PositionStorage_t) - sizeof(uint32_t));

    /* 擦除Flash扇区 */
    PositionStorageStatus_t status = FlashEraseSector();
    if (status != POS_STORAGE_OK) {
        return status;
    }

    /* 写入Flash */
    status = FlashWriteData(&new_data);
    if (status != POS_STORAGE_OK) {
        return status;
    }

    /* 更新缓存 */
    memcpy(&cached_data, &new_data, sizeof(PositionStorage_t));

    return POS_STORAGE_OK;
}

/**
  * @brief  从Flash加载位置
  */
PositionStorageStatus_t PositionStorage_Load(float* x, float* y, float* z) {
    if (!initialized) {
        return POS_STORAGE_NOT_INITIALIZED;
    }

    /* 验证缓存数据有效性 */
    if (cached_data.magic != POSITION_STORAGE_MAGIC) {
        return POS_STORAGE_INVALID;
    }

    /* 输出位置 */
    if (x != NULL) {
        *x = cached_data.position_x;
    }
    if (y != NULL) {
        *y = cached_data.position_y;
    }
    if (z != NULL) {
        *z = cached_data.position_z;
    }

    return POS_STORAGE_OK;
}

/**
  * @brief  检查是否需要回零
  * @note   这只是“Flash缓存是否可用”的判断，不是现场绝对安全判断。
  *         当前项目已经引入 XY/Z 参考闭环时，更不应该把这个结果当成免HOMING许可证。
  */
uint8_t PositionStorage_NeedHoming(void) {
    if (!initialized) {
        return 1;
    }

    /* 检查魔数 */
    if (cached_data.magic != POSITION_STORAGE_MAGIC) {
        return 1;
    }

    /* 检查位置范围 */
    if (!PositionStorage_IsValidPosition(cached_data.position_x,
                                          cached_data.position_y,
                                          cached_data.position_z)) {
        return 1;
    }

    return 0;
}

/**
  * @brief  清除存储的位置
  */
PositionStorageStatus_t PositionStorage_Clear(void) {
    if (!initialized) {
        return POS_STORAGE_NOT_INITIALIZED;
    }

    /* 擦除Flash扇区 */
    PositionStorageStatus_t status = FlashEraseSector();
    if (status != POS_STORAGE_OK) {
        return status;
    }

    /* 清空缓存 */
    memset(&cached_data, 0, sizeof(cached_data));

    return POS_STORAGE_OK;
}

/**
  * @brief  获取保存次数
  */
uint32_t PositionStorage_GetSaveCount(void) {
    if (!initialized || cached_data.magic != POSITION_STORAGE_MAGIC) {
        return 0;
    }
    return cached_data.save_count;
}

/**
  * @brief  检查位置是否在有效范围内
  * @note   这里只校验是否落在软件限位范围内，不判断参考点一致性。
  */
uint8_t PositionStorage_IsValidPosition(float x, float y, float z) {
    /* 检查X轴范围 */
    if (x < MIN_POSITION_X_MM || x > MAX_POSITION_X_MM) {
        return 0;
    }

    /* 检查Y轴范围 */
    if (y < MIN_POSITION_Y_MM || y > MAX_POSITION_Y_MM) {
        return 0;
    }

    /* 检查Z轴范围 */
    if (z < MIN_POSITION_Z_MM || z > MAX_POSITION_Z_MM) {
        return 0;
    }

    return 1;
}

/**
  * @brief  获取上次保存的时间戳
  */
uint32_t PositionStorage_GetLastSaveTimestamp(void) {
    if (!initialized || cached_data.magic != POSITION_STORAGE_MAGIC) {
        return 0;
    }
    return cached_data.timestamp;
}

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  计算CRC32
  * @note   使用简单的CRC32算法
  */
static uint32_t CalculateCRC32(const uint8_t* data, uint32_t length) {
    uint32_t crc = 0xFFFFFFFF;

    for (uint32_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0xEDB88320;
            } else {
                crc = crc >> 1;
            }
        }
    }

    return ~crc;
}

/**
  * @brief  擦除Flash扇区
  */
static PositionStorageStatus_t FlashEraseSector(void) {
    HAL_StatusTypeDef status;
    FLASH_EraseInitTypeDef erase_init;
    uint32_t sector_error;

    /* 解锁Flash */
    status = HAL_FLASH_Unlock();
    if (status != HAL_OK) {
        return POS_STORAGE_FLASH_ERROR;
    }

    /* 配置擦除参数 (H7: 需要指定Bank, 无VoltageRange用于扇区擦除) */
    erase_init.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase_init.Banks = POSITION_STORAGE_BANK;
    erase_init.Sector = POSITION_STORAGE_SECTOR;
    erase_init.NbSectors = 1;
    erase_init.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    /* 执行擦除 */
    status = HAL_FLASHEx_Erase(&erase_init, &sector_error);

    /* 锁定Flash */
    HAL_FLASH_Lock();

    if (status != HAL_OK) {
        return POS_STORAGE_FLASH_ERROR;
    }

    return POS_STORAGE_OK;
}

/**
  * @brief  写入数据到Flash (H7: 使用FLASH_TYPEPROGRAM_FLASHWORD，每次32字节)
  */
static PositionStorageStatus_t FlashWriteData(const PositionStorage_t* data) {
    HAL_StatusTypeDef status;
    uint32_t address = POSITION_STORAGE_ADDRESS;

    /* 解锁Flash */
    status = HAL_FLASH_Unlock();
    if (status != HAL_OK) {
        return POS_STORAGE_FLASH_ERROR;
    }

    /* H7 Flash Word编程：每次写入32字节(256bit)，数据必须32字节对齐 */
    uint32_t flash_words = sizeof(PositionStorage_t) / 32;
    const uint8_t *src = (const uint8_t *)data;

    for (uint32_t i = 0; i < flash_words; i++) {
        /* H7要求数据地址32字节对齐，PositionStorage_t已填充至64字节 */
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                                   address,
                                   (uint32_t)(src + i * 32));
        if (status != HAL_OK) {
            HAL_FLASH_Lock();
            return POS_STORAGE_FLASH_ERROR;
        }
        address += 32;
    }

    /* 锁定Flash */
    HAL_FLASH_Lock();

    return POS_STORAGE_OK;
}

/**
  * @brief  从Flash读取数据
  */
static void FlashReadData(PositionStorage_t* data) {
    /* 直接从Flash地址读取 */
    memcpy(data, (void*)POSITION_STORAGE_ADDRESS, sizeof(PositionStorage_t));
}
