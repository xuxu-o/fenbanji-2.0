#ifndef __XL9555_H
#define __XL9555_H

#include "stm32h7xx_hal.h"

#define XL9555_ADDR          (0x20U << 1)
#define XL9555_REG_INPUT0    0x00U
#define XL9555_REG_INPUT1    0x01U
#define XL9555_REG_CONFIG0   0x06U
#define XL9555_REG_CONFIG1   0x07U

/* 光电限位传感器引脚映射（输入芯片 0x20）
 *
 * ✅✅ 2026-11-20 硬件引脚互换已落码（见技术文档 §10.16）✅✅
 *   硬件接线实际接法（与设计相反），故两组传感器互换读取位：
 *     ① P17(X1 回零)  ↔  P03(Y1 普通限位)
 *     ② P16(X2 左限位) ↔  P04(Y1 回零)
 *   落地方式：**宏名（逻辑语义）保持不变，只交换位值**，全工程读引脚均用宏名，
 *   故边沿分派 / 电平复读 / 回零找限位 / 急停全部自动跟随，无其他改动点。
 *     XL9555_BIT_X_RIGHT   1U<<15(P17) → 1U<<3 (P03)
 *     XL9555_BIT_Y_LIMIT2  1U<<3 (P03) → 1U<<15(P17)
 *     XL9555_BIT_X2_LEFT   1U<<14(P16) → 1U<<4 (P04)
 *     XL9555_BIT_Y_REF     1U<<4 (P04) → 1U<<14(P16)
 *   🚨 两组性质不同：回零位=停轴锚零；普通限位=无条件急停+锁存故障。不可只换一半。
 *   🚨 后续若再次改硬件接线，必须同步改这里，否则 X1 回零会超时、Y1 途中会被误判急停。
 *   ⚠️ 注意：互换后 X2_LEFT 与 Y_REF 的**宏名不再对应引脚号**，宏名只表达逻辑语义，
 *      实际物理引脚一律看行尾注释。
 */
#define XL9555_BIT_X_RIGHT   (1U << 3)   /* P03 - X轴右限位（回零）｜2026-11-20 由 P17 换到 P03 */
#define XL9555_BIT_Z_LOWER   (1U << 1)   /* P01 - Z轴下限位 */
#define XL9555_BIT_Y_REF     (1U << 14)  /* P16 - Y轴限位（回零）｜10-12 由 P02→P04，11-20 由 P04→P16 */
#define XL9555_BIT_Y_LIMIT2  (1U << 15)  /* P17 - Y轴普通限位（纯安全，非回零）｜11-20 由 P03→P17 */
#define XL9555_BIT_Z_UPPER   (1U << 5)   /* P05 - Z轴上限位（回零） */
#define XL9555_BIT_X_LEFT    (1U << 7)   /* P07 - X轴左限位 */

/* 四代机臂2限位（注意丝印无 P08/P09，P10~P17 从 bit8 起跳号：
 * P13=(1<<11)、P14=(1<<12)、P15=(1<<13)、P16=(1<<14)、P17=(1<<15)）
 * ⚠️ 2026-11-20 互换后：`XL9555_BIT_X2_LEFT` 已改指 P04(bit4)，不再遵循上面这条跳号规则；
 *    宏名只表达逻辑语义（臂2 X 左限位），物理引脚看行尾注释。 */
#define XL9555_BIT_X2_RIGHT  (1U << 2)   /* P02 - 臂2 X 外侧限位（回零）
                                          * 2026-11-21 12:22 用户要求「改回 P02」：位值 bit0(P00) → bit2(P02)。
                                          * ⚠️ 硬件必须同步插在 **P02**，否则回零找不到传感器会一直朝外走到软限位/超时。
                                          * 溯源：11-07 设计表原本就是 P02(bit2)、P00 空闲；11-21 凌晨曾误判为注释笔误，
                                          *      只改注释未改位值；本次按用户口径正式改回 P02。 */
#define XL9555_BIT_Z2_UPPER  (1U << 6)   /* P06 - 臂2 Z 上限位 */
#define XL9555_BIT_Y2_REF    (1U << 11)  /* P13 - 臂2 Y 限位（回零） */
#define XL9555_BIT_Z2_LOWER  (1U << 12)  /* P14 - 臂2 Z 下限位 */
#define XL9555_BIT_Y2_LIMIT  (1U << 13)  /* P15 - 臂2 Y 普通限位 */
#define XL9555_BIT_X2_LEFT   (1U << 4)   /* P04 - 臂2 X 左限位｜2026-11-20 由 P16 换到 P04 */

/* 历史别名：P00(bit0)，三代机时期的 X 限位输入位，当前全工程无引用、仅留作对照。
 * 2026-11-21 12:22 起 `XL9555_BIT_X2_RIGHT` 已改回 P02(bit2)，**两者不再是同一位** ⇒ P00 重新空闲。 */
#define XL9555_BIT_X_RIGHT_OLD_P00 (1U << 0)

/* 输入缓存刷新周期。状态机任务周期为 10 ms，5 ms 可避免限位变化等待过久。 */
#ifndef XL9555_POLL_PERIOD_MS
#define XL9555_POLL_PERIOD_MS 5U
#endif

HAL_StatusTypeDef XL9555_Init(void);
HAL_StatusTypeDef XL9555_Read_Input(uint16_t *value);
void XL9555_Process(void);
void XL9555_NotifyInt(void);
uint8_t XL9555_ReadPin(uint16_t bit_mask);
void XL9555_UpdateInputCache(uint16_t value);

#endif
