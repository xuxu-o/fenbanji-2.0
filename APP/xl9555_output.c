#include "xl9555_output.h"

extern I2C_HandleTypeDef hi2c3;

#define XL9555_REG_INPUT0            0x00U
#define XL9555_REG_INPUT1            0x01U
#define XL9555_REG_OUTPUT0           0x02U
#define XL9555_REG_OUTPUT1           0x03U
#define XL9555_REG_POLARITY0         0x04U
#define XL9555_REG_POLARITY1         0x05U
#define XL9555_REG_CONFIG0           0x06U
#define XL9555_REG_CONFIG1           0x07U

#define XL9555_I2C_TIMEOUT_MS        100U
#define XL9555_I2C_READY_TRIALS      3U

static uint16_t output_latch;

static HAL_StatusTypeDef XL9555_WriteRegister(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c3,
                             XL9555_OUTPUT_I2C_ADDR,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &value,
                             1U,
                             XL9555_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef XL9555_ReadRegister(uint8_t reg, uint8_t *value)
{
    if (value == NULL)
    {
        return HAL_ERROR;
    }

    return HAL_I2C_Mem_Read(&hi2c3,
                            XL9555_OUTPUT_I2C_ADDR,
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            value,
                            1U,
                            XL9555_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef XL9555_WritePair(uint8_t reg0, uint16_t value)
{
    HAL_StatusTypeDef status;

    status = XL9555_WriteRegister(reg0, (uint8_t)value);
    if (status != HAL_OK)
    {
        return status;
    }

    return XL9555_WriteRegister((uint8_t)(reg0 + 1U),
                                (uint8_t)(value >> 8));
}

static HAL_StatusTypeDef XL9555_ReadPair(uint8_t reg0, uint16_t *value)
{
    HAL_StatusTypeDef status;
    uint8_t low;
    uint8_t high;

    if (value == NULL)
    {
        return HAL_ERROR;
    }

    status = XL9555_ReadRegister(reg0, &low);
    if (status != HAL_OK)
    {
        return status;
    }

    status = XL9555_ReadRegister((uint8_t)(reg0 + 1U), &high);
    if (status == HAL_OK)
    {
        *value = ((uint16_t)high << 8) | low;
    }

    return status;
}

HAL_StatusTypeDef XL9555_Output_IsReady(void)
{
    return HAL_I2C_IsDeviceReady(&hi2c3,
                                 XL9555_OUTPUT_I2C_ADDR,
                                 XL9555_I2C_READY_TRIALS,
                                 XL9555_I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef XL9555_Output_Init(uint16_t initial_value)
{
    HAL_StatusTypeDef status;

    status = XL9555_Output_IsReady();
    if (status != HAL_OK)
    {
        return status;
    }

    /* Load the desired levels before enabling outputs to avoid glitches. */
    status = XL9555_WritePair(XL9555_REG_OUTPUT0, initial_value);
    if (status != HAL_OK)
    {
        return status;
    }

    status = XL9555_WritePair(XL9555_REG_POLARITY0, 0x0000U);
    if (status != HAL_OK)
    {
        return status;
    }

    /* Configuration bit 0 selects output; configure all 16 pins as outputs. */
    status = XL9555_WritePair(XL9555_REG_CONFIG0, 0x0000U);
    if (status == HAL_OK)
    {
        output_latch = initial_value;
    }

    return status;
}

HAL_StatusTypeDef XL9555_Output_Write(uint16_t value)
{
    HAL_StatusTypeDef status;

    status = XL9555_WritePair(XL9555_REG_OUTPUT0, value);
    if (status == HAL_OK)
    {
        output_latch = value;
    }

    return status;
}

HAL_StatusTypeDef XL9555_Output_WritePin(uint8_t port,
                                         uint8_t pin,
                                         GPIO_PinState state)
{
    uint8_t bit_index;
    uint16_t new_value;

    if ((port > 1U) || (pin > 7U))
    {
        return HAL_ERROR;
    }

    bit_index = (uint8_t)((port * 8U) + pin);
    new_value = output_latch;

    if (state == GPIO_PIN_SET)
    {
        new_value |= (uint16_t)(1UL << bit_index);
    }
    else
    {
        new_value &= (uint16_t)~(1UL << bit_index);
    }

    return XL9555_Output_Write(new_value);
}

HAL_StatusTypeDef XL9555_Output_ReadLatch(uint16_t *value)
{
    return XL9555_ReadPair(XL9555_REG_OUTPUT0, value);
}

HAL_StatusTypeDef XL9555_Output_ReadPins(uint16_t *value)
{
    return XL9555_ReadPair(XL9555_REG_INPUT0, value);
}
