#include "stm32h7xx_hal.h"
#include "main.h"
#include "XL9555.h"
#include "xl9555_output.h"

extern I2C_HandleTypeDef hi2c3;

// 正确地址！！！




static uint16_t last_valid = 0xFFFFU;

/* [改] PC8 外部中断只置这个标志；I2C 读一律放到任务上下文（XL9555_Process）。
   原来在中断里直接读 I2C：一旦 PC8 被噪声/接线打成高频，中断就会不停跑
   阻塞 I2C（超时 100ms），把 SysTick 和所有任务饿死（实测：电机一转 tick 就停）。 */
static volatile uint8_t int_pending = 0U;

void XL9555_NotifyInt(void)
{
    int_pending = 1U;
}

HAL_StatusTypeDef XL9555_Read_Input(uint16_t *value)
{
    uint8_t data[2];
    HAL_StatusTypeDef status;

    if (value == NULL)
    {
        return HAL_ERROR;
    }

    if (XL9555_I2C_Lock() != HAL_OK) {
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

    XL9555_I2C_Unlock();

    return status;
}

HAL_StatusTypeDef XL9555_Init(void)
{
    uint8_t cfg[2] = {0xFFU, 0xFFU};
    HAL_StatusTypeDef status;

    if (XL9555_I2C_Lock() != HAL_OK) {
        return HAL_ERROR;
    }

    status = HAL_I2C_Mem_Write(
        &hi2c3,
        XL9555_ADDR,
        XL9555_REG_CONFIG0,
        I2C_MEMADD_SIZE_8BIT,
        cfg,
        2U,
        100U
    );

    XL9555_I2C_Unlock();

    if (status != HAL_OK)
    {
        return status;
    }

    return XL9555_Read_Input(&last_valid);
}
uint32_t tick_test = 0;
// 主循环调用
void XL9555_Process(void)
{
    static uint32_t tick = 0U;
    static uint8_t  edge_armed = 0U;   /* [加固] 首帧不判边沿：用第一次成功读到的值当基准 */
    uint16_t now;
    uint16_t rising_edge;

    /* 有 INT 变化 → 立即服务；否则按 POLL_PERIOD 兜底轮询（防 INT 丢失）。
       两种情况都在本任务里读：读速率被任务周期天然限住，PC8 再抖也打不成风暴。 */
    if ((int_pending == 0U) && ((HAL_GetTick() - tick) < XL9555_POLL_PERIOD_MS))
    {
        return;
    }
    int_pending = 0U;
    tick = HAL_GetTick();
		tick_test = tick;
    if (XL9555_Read_Input(&now) != HAL_OK)
    {
        return;
    }

    /* [加固] 第一次成功读到值只建立基准、不判边沿。
       否则：若 XL9555_Init() 那次读失败，last_valid 会停在 0xFFFF，而 Z 上限(P05)
       等平时就是"压住"的，首帧就会被误判成上升沿 → 误锁存故障 → 急停 + XY 失能（没脉冲）。 */
    if (edge_armed == 0U) {
        edge_armed = 1U;
        last_valid = now;
        return;
    }

    /* 边沿检测：1→0 表示该路光电命中（低电平触发）。 */
    rising_edge = (uint16_t)(~now) & last_valid;
    last_valid = now;

    if (rising_edge & XL9555_BIT_X_RIGHT)  { SafetyMonitor_OnGpioExti(XY_REF_X_Pin); }    /* P03 臂1 X 回零（11-20 由 P17 换入） */
    if (rising_edge & XL9555_BIT_Y_REF)    { SafetyMonitor_OnGpioExti(XY_REF_Y_Pin); }    /* P16 臂1 Y 回零（11-20 由 P04 换入） */
    if (rising_edge & XL9555_BIT_Z_UPPER)  { SafetyMonitor_OnGpioExti(Z_REF_UPPER_Pin); } /* P05 */
    if (rising_edge & XL9555_BIT_Z_LOWER)  { SafetyMonitor_OnGpioExti(Z_REF_LOWER_Pin); } /* P01 */
    if (rising_edge & XL9555_BIT_Y_LIMIT2) { SafetyMonitor_OnGpioExti(Y_LIMIT2_Pin); }    /* P17 臂1 Y 普通限位（11-20 由 P03 换入） */
    if (rising_edge & XL9555_BIT_X_LEFT)   { SafetyMonitor_OnGpioExti(X_LEFT_Pin); }      /* P07 */
    if (rising_edge & XL9555_BIT_X2_RIGHT) { SafetyMonitor_OnGpioExti(X2_RIGHT_Pin); }    /* P02 臂2 X 回零（11-21 12:22 改回 bit2） */
    if (rising_edge & XL9555_BIT_Z2_UPPER) { SafetyMonitor_OnGpioExti(Z2_UPPER_Pin); }    /* P06 臂2 Z 上 */
    if (rising_edge & XL9555_BIT_Y2_REF)   { SafetyMonitor_OnGpioExti(Y2_REF_Pin); }      /* P13 臂2 Y 回零 */
    if (rising_edge & XL9555_BIT_Z2_LOWER) { SafetyMonitor_OnGpioExti(Z2_LOWER_Pin); }    /* P14 臂2 Z 下 */
    if (rising_edge & XL9555_BIT_Y2_LIMIT) { SafetyMonitor_OnGpioExti(Y2_LIMIT_Pin); }    /* P15 臂2 Y 普通 */
    if (rising_edge & XL9555_BIT_X2_LEFT)  { SafetyMonitor_OnGpioExti(X2_LEFT_Pin); }     /* P04 臂2 X 左（11-20 由 P16 换入） */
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
