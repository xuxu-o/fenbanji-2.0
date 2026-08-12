#include "stm32h7xx_hal.h"
#include "XL9555.h"

extern I2C_HandleTypeDef hi2c3;

// 正确地址！！！




static uint16_t last_valid = 0xFFFFU;

HAL_StatusTypeDef XL9555_Read_Input(uint16_t *value)
{
    uint8_t data[2];
    HAL_StatusTypeDef status;

    if (value == NULL)
    {
        return HAL_ERROR;
    }

    status = HAL_I2C_Mem_Read(
        &hi2c3,
        XL9555_ADDR,
        XL9555_REG_INPUT0,
        I2C_MEMADD_SIZE_8BIT,
        data,
        2U,
        100U
    );

    if (status == HAL_OK)
    {
        *value = ((uint16_t)data[1] << 8) | data[0];
    }

    return status;
}

HAL_StatusTypeDef XL9555_Init(void)
{
    uint8_t cfg[2] = {0xFFU, 0xFFU};
    HAL_StatusTypeDef status;

    status = HAL_I2C_Mem_Write(
        &hi2c3,
        XL9555_ADDR,
        XL9555_REG_CONFIG0,
        I2C_MEMADD_SIZE_8BIT,
        cfg,
        2U,
        100U
    );

    if (status != HAL_OK)
    {
        return status;
    }

    return XL9555_Read_Input(&last_valid);
}
// 主循环调用
void XL9555_Process(void)
{
    static uint32_t tick = 0U;
    uint16_t now;

    if ((HAL_GetTick() - tick) < 50U)
    {
        return;
    }
    tick = HAL_GetTick();

    if (XL9555_Read_Input(&now) != HAL_OK)
    {
        return;
    }

    if (now != last_valid)
    {
        last_valid = now;
    }
}

/**
  * @brief  读取指定引脚状态（从缓存值读取，不直接访问 I2C）
  * @param  bit_mask: 引脚位掩码（如 XL9555_BIT_X_RIGHT）
  * @retval 1=引脚激活（低电平触发），0=引脚未激活
  * @note   光电传感器低电平触发：bit=0 表示传感器命中，返回 1
  */
uint8_t XL9555_ReadPin(uint16_t bit_mask)
{
    /* 低电平触发：bit 为 0 表示传感器命中 */
    return (last_valid & bit_mask) == 0U ? 1U : 0U;
}

/**
  * @brief  用实时读到的输入寄存器值更新电平缓存
  * @param  value: XL9555_Read_Input 读到的 16 位输入状态
  * @note   供 INT 中断处理在读到实时状态后立即同步缓存：
  *         OnGpioExti 的电平过滤和各处理函数的去抖复读都经
  *         XL9555_ReadPin 读本缓存，若只靠 50ms 轮询刷新，
  *         边沿事件会被最长 50ms 前的旧缓存系统性丢弃
  */
void XL9555_UpdateInputCache(uint16_t value)
{
    last_valid = value;
}
