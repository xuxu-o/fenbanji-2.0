/**
  ******************************************************************************
  * @file           : hc595_driver.c
  * @brief          : 74HC595驱动层实现
  ******************************************************************************
  * @attention
  *
  * 【模块定位】
  * 本模块是74HC595移位寄存器的底层驱动，负责GPIO操作和时序控制。
  * 位于整个电磁阀控制系统的最底层，直接操作硬件引脚。
  *
  * 【74HC595芯片简介】
  * - 8位串行输入、并行输出移位寄存器
  * - 支持级联（多片串联，扩展输出位数）
  * - 三线控制：DS（数据）、SCK（移位时钟）、RCK（锁存时钟）
  * - 输出锁存：数据移位完成后，通过RCK锁存到输出端
  *
  * 【硬件架构】
  * 4路独立控制器，每路控制一组电磁阀：
  * - HC595_LINE1_Y: Line1 Y轴（1片595，8位，控制4个电磁阀）
  * - HC595_LINE1_Z: Line1 Z轴（4片595级联，32位，控制32个电磁阀）
  * - HC595_LINE2_Y: Line2 Y轴（1片595，8位，控制4个电磁阀）
  * - HC595_LINE2_Z: Line2 Z轴（4片595级联，32位，控制32个电磁阀）
  *
  * 【引脚映射】
  * Line1_Y: DS1/SCK1/RCK1 (GPIOF)
  * Line1_Z: DS2/SCK2/RCK2 (GPIOA/GPIOB)
  * Line2_Y: DS3/SCK3/RCK3 (GPIOB/GPIOC)
  * Line2_Z: DS4/SCK4/RCK4 (GPIOF)
  *
  * 【时序说明】
  * 1. 数据移位：DS设置数据位，SCK上升沿捕获数据
  * 2. 级联传输：先发送的数据会被推到最后一片
  * 3. 输出锁存：RCK上升沿将移位寄存器的数据锁存到输出端
  * 4. MSB优先：每个字节从最高位开始发送
  *
  * 【级联原理】
  * 多片595级联时，第一片的Q7'（串行输出）连接到第二片的DS（串行输入）
  * 发送顺序：从最后一片开始发送，先发送的数据会被推到最后一片
  * 示例：4片级联，发送顺序为 data[3] → data[2] → data[1] → data[0]
  *
  * 【调用关系】
  * valve_control.c → hc595_driver.c → HAL_GPIO → 硬件引脚
  * 业务层调用 → 驱动层操作 → HAL库封装 → 寄存器操作
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "hc595_driver.h"
#include "main.h"

/* Private variables ---------------------------------------------------------*/

/**
  * @brief  74HC595引脚映射表（静态常量）
  * @note   【数据结构】
  *         - 4路独立控制器，每路包含DS/SCK/RCK三个引脚
  *         - 使用静态常量数组，编译时确定，运行时只读
  *         - 引脚定义来自main.h（由STM32CubeMX生成）
  * @note   【映射关系】
  *         - [0] HC595_LINE1_Y: DS1/SCK1/RCK1
  *         - [1] HC595_LINE1_Z: DS2/SCK2/RCK2
  *         - [2] HC595_LINE2_Y: DS3/SCK3/RCK3
  *         - [3] HC595_LINE2_Z: DS4/SCK4/RCK4
  * @note   【设计理念】
  *         - 集中管理引脚映射，便于维护和修改
  *         - 如果硬件连接变化，只需修改此表
  *         - 通过控制器ID索引，快速获取对应引脚组
  */
static const HC595_PinGroup_t g_pin_groups[HC595_MAX_CONTROLLERS] = {
    /* HC595_LINE1_Y: 电磁阀控制 (DS=PF6, SCK=PF7, RCK=PF8, 1片8位) */
    {
        .DS_Port  = VALVE_DS_GPIO_Port,
        .DS_Pin   = VALVE_DS_Pin,
        .SCK_Port = VALVE_SCK_GPIO_Port,
        .SCK_Pin  = VALVE_SCK_Pin,
        .RCK_Port = VALVE_RCK_GPIO_Port,
        .RCK_Pin  = VALVE_RCK_Pin
    },
    /* HC595_LINE1_Z: 未使用，置零 */
    { NULL, 0, NULL, 0, NULL, 0 },
    /* HC595_LINE2_Y: 未使用，置零 */
    { NULL, 0, NULL, 0, NULL, 0 },
    /* HC595_LINE2_Z: 未使用，置零 */
    { NULL, 0, NULL, 0, NULL, 0 }
};

/* Private function prototypes -----------------------------------------------*/
static inline void HC595_Delay(void);

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化所有74HC595控制器
  * @note   【调用时机】在Valve_Init()中调用，系统上电初始化
  * @note   【初始化流程】
  *         1. 使能GPIO时钟（GPIOA/B/C/F）
  *         2. 配置GPIO为推挽输出模式
  *         3. 初始化引脚电平为低（安全态）
  *         4. 写入全0数据到所有控制器（关闭所有电磁阀）
  * @note   【GPIO配置】
  *         - 模式：推挽输出（GPIO_MODE_OUTPUT_PP）
  *         - 上拉：无上拉下拉（GPIO_NOPULL）
  *         - 速度：中速（GPIO_SPEED_FREQ_MEDIUM，足够驱动595）
  * @note   【安全态】
  *         - 所有引脚初始化为低电平
  *         - 所有595芯片写入全0（关闭所有电磁阀）
  *         - 确保上电时不会误触发电磁阀
  * @note   【时钟使能】
  *         - GPIOA: DS2（Line1_Z部分引脚）
  *         - GPIOB: SCK2/RCK2/DS3（Line1_Z和Line2_Y部分引脚）
  *         - GPIOC: SCK3/RCK3（Line2_Y部分引脚）
  *         - GPIOF: DS1/SCK1/RCK1/DS4/SCK4/RCK4（Line1_Y和Line2_Z引脚）
  * @retval 无
  */
void HC595_Init(void) {
    /* GPIO已在MX_GPIO_Init中初始化(PF6/PF7/PF8)，此处只需写全0安全态 */
    uint8_t zero = 0;
    HC595_WriteChain(HC595_LINE1_Y, &zero, 1);
}

/**
  * @brief  向级联的74HC595芯片写入数据
  * @param  controller: 控制器ID (HC595_LINE1_Y ~ HC595_LINE2_Z)
  * @param  data: 数据数组指针 (data[0]=第1片, data[1]=第2片, ...)
  * @param  chip_count: 级联芯片数量 (1-4)
  * @note   级联发送顺序：从最后一片开始发送（先发送的数据会被推到最后一片）
  * @note   MSB优先发送，每位数据通过SCK上升沿捕获，RCK上升沿锁存输出
  * @retval 无
  */
void HC595_WriteChain(HC595_Controller_t controller, const uint8_t* data, uint8_t chip_count) {
    /* 参数检查 */
    if (controller >= HC595_MAX_CONTROLLERS || data == NULL || chip_count == 0 || chip_count > 4) {
        return;
    }

    const HC595_PinGroup_t* pins = &g_pin_groups[controller];

    /* 检查引脚组是否有效（未使用的控制器DS_Port为NULL） */
    if (pins->DS_Port == NULL) {
        return;
    }

    /* 从最后一片开始发送（级联特性：先发送的数据会被推到最后一片） */
    for (int8_t chip = chip_count - 1; chip >= 0; chip--) {
        uint8_t byte = data[chip];

        /* 发送8位数据（MSB优先） */
        for (uint8_t bit = 0; bit < 8; bit++) {
            /* 1. 设置数据位 */
            HAL_GPIO_WritePin(pins->DS_Port, pins->DS_Pin,
                             (byte & 0x80) ? GPIO_PIN_SET : GPIO_PIN_RESET);
            byte <<= 1;

            /* 2. 产生SCK上升沿（数据在上升沿被捕获） */
            HAL_GPIO_WritePin(pins->SCK_Port, pins->SCK_Pin, GPIO_PIN_SET);
            HC595_Delay();
            HAL_GPIO_WritePin(pins->SCK_Port, pins->SCK_Pin, GPIO_PIN_RESET);
        }
    }

    /* 3. 产生RCK上升沿（锁存输出） */
    HAL_GPIO_WritePin(pins->RCK_Port, pins->RCK_Pin, GPIO_PIN_SET);
    HC595_Delay();
    HAL_GPIO_WritePin(pins->RCK_Port, pins->RCK_Pin, GPIO_PIN_RESET);
}

/**
  * @brief  获取控制器对应的引脚组
  * @param  controller: 控制器ID
  * @retval 引脚组指针（静态常量），无效ID返回NULL
  */
const HC595_PinGroup_t* HC595_GetPinGroup(HC595_Controller_t controller) {
    if (controller >= HC595_MAX_CONTROLLERS) {
        return NULL;
    }
    /* 未使用的控制器DS_Port为NULL，调用者需检查 */
    return &g_pin_groups[controller];
}

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  内联延迟函数（约100ns @ 168MHz）
  * @note   使用__NOP()指令实现，避免函数调用开销
  * @retval 无
  */
static inline void HC595_Delay(void) {
    __NOP(); __NOP(); __NOP(); __NOP();
    __NOP(); __NOP(); __NOP(); __NOP();
}
