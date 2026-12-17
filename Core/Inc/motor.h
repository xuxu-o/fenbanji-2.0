/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor.h
  * @brief          : 电机控制模块头文件
  *                   包含伺服电机控制的定义和函数声明
  *                   四代机双臂六轴：臂1 X=PB8/TIM16_CH1 Y=PC6/TIM8_CH1  Z=PB0/TIM3_CH3
  *                                     臂2 X=PB9/TIM17_CH1 Y=PF8/TIM13_CH1 Z=PF9/TIM14_CH1
  *                   传送带 PD12/TIM4_CH1；详见 motor.c 的 axis_config[] / s_axis_dir[]
  ******************************************************************************
  * @attention
  *
  * STM32F103C8T6 伺服电机控制系统
  * - 脉冲输出: PA8 (TIM1_CH1)
  * - 方向控制: PA7
  * - 使能控制: PA6 (光耦反向：高电平有效)
  * - 每圈脉冲数: 10000
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "mydefine.h"
/* Exported types ------------------------------------------------------------*/

/**
  * @brief  电机运行状态枚举
  */
typedef enum {
    MOTOR_STATE_IDLE = 0,    /**< 空闲状态，可接收新命令 */
    MOTOR_STATE_RUNNING      /**< 运行状态，正在执行运动命令 */
} Motor_State_t;

/**
  * @brief  电机方向枚举
  */
typedef enum {
    MOTOR_DIR_CW = 0,        /**< 顺时针（正转） */
    MOTOR_DIR_CCW            /**< 逆时针（反转） */
} Motor_Direction_t;


/**
  * @brief  电机操作状态枚举
  */
typedef enum {
    MOTOR_OK = 0,            /**< 操作成功 */
    MOTOR_BUSY,              /**< 电机忙，拒绝新命令 */
    MOTOR_INVALID_PARAM,     /**< 参数无效 */
    MOTOR_NOT_ENABLED,       /**< 电机未使能 */
    MOTOR_Z_NOT_SAFE,        /**< X/Y运动前Z轴未确认到上限位 */
    MOTOR_DIR_WRITE_FAIL     /**< 方向信号(DIR)写入失败，禁止发脉冲 */
} Motor_Status_t;

/**
  * @brief  梯形加减速阶段枚举
  */
typedef enum {
    RAMP_IDLE = 0,           /**< 空闲（无加减速） */
    RAMP_ACCEL,              /**< 加速阶段 */
    RAMP_CRUISE,             /**< 匀速阶段 */
    RAMP_DECEL               /**< 减速阶段 */
} Ramp_Phase_t;

/**
  * @brief  电机控制句柄结构体
  */
typedef struct {
    volatile uint32_t target_pulses;      /**< 目标脉冲数 */
    volatile uint32_t current_pulses;     /**< 当前脉冲数 */
    volatile Motor_State_t state;         /**< 运行状态 */
    Motor_Direction_t direction;          /**< 当前方向 */
    uint8_t enabled;                      /**< 使能状态 (1=使能, 0=禁用) */
    void (*complete_callback)(void);      /**< 运动完成回调函数 */

    /* 梯形加减速（David Austin整数算法） */
    volatile Ramp_Phase_t ramp_phase;     /**< 当前加减速阶段 */
    volatile uint32_t ramp_step;          /**< 加速段内步号（从1开始） */
    volatile uint32_t current_period;     /**< 当前ARR值 */
    volatile int32_t  ramp_rest;          /**< 余数累积（消除整数截断误差） */
    uint32_t accel_pulses;                /**< 加速段脉冲数 */
    uint32_t decel_start_pulse;           /**< 减速起始脉冲位置 */
    uint32_t cruise_period;               /**< 匀速段ARR（目标频率对应值） */
    uint32_t start_period;                /**< 起步ARR（起步频率对应值） */
    uint32_t decel_end_period;            /**< 减速段终点ARR（独立收尾频率对应值，2026-10-23 拆出） */
} Motor_HandleTypeDef;

/**
  * @brief  轴ID枚举（底层驱动层）
  */
/* 四代机双臂：本枚举与 MotorAxis_t 必须严格同序同值。
 * APP 层存在 (Axis_ID_t)axis / (MotorAxis_t)axis 双向强转，数值错位会在
 * ISR 完成回调里造成数组越界写。臂1 保持 0/1/2 与三代机一致，臂2 为 3/4/5。 */
typedef enum {
    AXIS_X1 = 0,                           /**< 臂1 X：PB8  / TIM16_CH1 */
    AXIS_Y1,                               /**< 臂1 Y：PC6  / TIM8_CH1  */
    AXIS_Z1,                               /**< 臂1 Z：PB0  / TIM3_CH3  */
    AXIS_X2,                               /**< 臂2 X：PB9  / TIM17_CH1 */
    AXIS_Y2,                               /**< 臂2 Y：PF8  / TIM13_CH1 */
    AXIS_Z2,                               /**< 臂2 Z：PF9  / TIM14_CH1 */
    AXIS_COUNT                             /**< 轴数量 = 6 */
} Axis_ID_t;

/**
 * @brief  加减速 / 脉冲定时器诊断快照（只读）
 * @note   用于把"时序类改动"在硬件上自证：改 PSC、改起步频率后，
 *         语法通过并不代表寄存器真的按预期生效，必须回读实值。
 */
typedef struct {
    uint32_t psc;             /**< 定时器真实 PSC，应为 MOTOR_TIM_PSC(9) */
    uint32_t arr;             /**< 定时器当前 ARR */
    uint32_t tim_clk;         /**< 本轴换算所用计数时钟，应为 20000000 */
    uint32_t start_freq_hz;   /**< 本轴起步频率（RAMP_START_FREQ_*_HZ） */
    uint32_t start_period;    /**< 起步 ARR（斜坡起点） */
    uint32_t cruise_period;   /**< 巡航 ARR（斜坡终点） */
    uint16_t rpm;             /**< 当前目标 RPM */
} Motor_RampDiag_t;

/* Exported constants --------------------------------------------------------*/

/** @defgroup Motor_Constants 电机常量
  * @{
  */

/**
 * 各轴每圈脉冲数（电子齿轮比）
 *
 * 说明：
 * 1. 这里定义的是“驱动器每转一圈，下位机需要输出多少脉冲”
 * 2. 三轴驱动器均配置为 200步 × 16细分 = 3200 脉冲/圈：
 *    - X: 3200 脉冲/圈
 *    - Y: 3200 脉冲/圈
 *    - Z: 3200 脉冲/圈
 * 3. 这组常量是位移/速度换算的第一真值源；
 *    后续凡是 RPM/频率/位移换算，都必须与这里保持一致
 */
#define PULSES_PER_REV_X            3200U    /* X轴: 200步 × 16细分 = 3200 脉冲/圈 */
#define PULSES_PER_REV_Y            3200U    /* Y轴: 200步 × 16细分 = 3200 脉冲/圈 */
#define PULSES_PER_REV_Z            3200U    /* Z轴: 200步 × 16细分 = 3200 脉冲/圈 */

/* 兼容保留：旧通用换算默认按X轴口径解释。
 * 新功能不要再把它当“三轴统一每圈脉冲数”使用；
 * 当前 Y 轴提速主链路已经不再依赖这个宏做真值计算。 */
#define PULSES_PER_REVOLUTION       PULSES_PER_REV_X

/** 每度脉冲数（兼容保留，默认按X轴每圈脉冲数） */
#define PULSES_PER_DEGREE           (PULSES_PER_REVOLUTION / 360.0f)

/** 最小角度分辨率（度） */
#define MOTOR_MIN_ANGLE_RESOLUTION  0.036f

/** @defgroup Motor_Speed_Limits 电机速度限制
  * @{
  */
/* ===== 整机半速档（2026-09-27：全部运动速度按 1/2 落地）=====
 * 口径：所有"速度设定值(RPM)"减半；MOTOR_MAX_RPM_* 是机械/频率保护天花板，
 *       不是运行速度，保持原值不动。
 * 注意 MOTOR_MIN_RPM 必须一起放宽：Axis_SetSpeed_RPM() 会先把 RPM 钳到 MOTOR_MIN_RPM，
 * 若维持 60，角落回零 80→40、Z 回零主段 117→58、Z 慢爬 50→25 会被静默顶回 60，半速档局部失效。
 * 它只是"防 ARR 溢出"的技术底线（原 60 对应旧 200MHz 时钟的溢出点），并非运行速度：
 * 现在 20MHz 下溢出点是 305Hz ≈ 5.7RPM，取 20 既留足余量又不会钳住任何已减半的设定值。 */
/* 轴级 RPM 上限：
 * - 三轴 PPR 统一为 3200，RPM 上限受最大脉冲频率二次限制
 * - 200kHz / 3200 × 60 = 3750 RPM 为频率上限
 * - 上限是保护值，不随半速档调整 */
#define MOTOR_MIN_RPM               20U      /**< 最小转速技术底线（半速档环境放宽，非运行速度） */
#define MOTOR_MAX_RPM_X             2446U    /**< X轴最高档约900mm/s（145脉冲/mm、3200脉冲/圈） */
#define MOTOR_MAX_RPM_Y             2446U    /**< Y轴最高档约900mm/s（145脉冲/mm、3200脉冲/圈） */
#define MOTOR_MAX_RPM_Z             550U     /**< Z轴最大转速（保护天花板）：2026-10-23 提速 Z 最高 645mm/s(520RPM) → 500→550 留余量 */
/* 兼容保留：旧通用限幅默认按X轴解释。 */
#define MOTOR_MAX_RPM               MOTOR_MAX_RPM_X
#define MOTOR_DEFAULT_RPM           100U     /**< 默认转速（半速档：200→100） */
#define MOTOR_RPM_Z                 75U      /**< Z轴常速档（半速档：150→75） */
#define MOTOR_RPM_Z_FAST            125U     /**< Z轴快速档（半速档：250→125） */

/* 生产基准转速 = **X/Y 三段速的"1 段"锚点**（2026-10-01 起 X 与 Y 的档位已各自独立）：
 *   1 段（行程 <300mm）  → 本宏
 *   2 段（300~500mm）    → X 790RPM / Y 313RPM（APP/production_motor.c 的 X/Y_SPEED_TIER2_RPM）
 *   3 段（>=500mm）      → X 872RPM / Y 354RPM（同上 TIER3）
 * 2026-09-27 演进：Y 440→220（半速）→440（翻倍）→330（3/4）→**300**；X 210→105→200→400（翻倍）→**300**。
 * 🔴 2026-10-01 现场只改 **X 轴**，当日共六轮 350/500/600 → 400/550/700 → 400/600/800
 *    → 350/550/750 → 320/520/720 → **X = 400 / 600 / 800 RPM（撤回降速）**
 *    （Y 全程保持 300/450/500 未动）。
 * 🔴 2026-10-08 用户要求 **X/Y 限速 <500mm/s**：X 2/3 段 550/750→**543**（≈499.3mm/s）、
 *    Y 三档 300/450/500→**271**（≈498.4mm/s）；X 1 段 400（≈367.8mm/s）未超、不动。
 *    ⇒ 因此原本"X/Y 共用"的 2/3 段宏被拆成每轴独立（`X_SPEED_TIER*` / `Y_SPEED_TIER*`）。
 * 🔴 2026-10-08 再改：用户要求 **X/Y 运动最高速度 = 400mm/s**：X 2/3 段 543→**435**（=400.0mm/s）、
 *    Y 三档（含 1 段基准）271→**217**（≈399.1mm/s；218→400.9 超限）。
 * 🔴 2026-10-08 三改：用户要求 **X/Y 运动最高速度 = 200mm/s（全部统一）**：
 *    X 1 段 400→**217**、X 2/3 段 435→**217**（≈199.5mm/s）；Y 三档 217→**108**（≈198.6mm/s）。
 *    ⇒ X/Y 三档当时**同速**（按距分档不再产生速度差；Z 轴分档不变）。
 * 🔴 2026-10-11 四改：用户要求 **最高档 600mm/s、逐级递减 75**（只改 XY）：
 *    3 段 = 600、2 段 = 525、1 段 = 450 mm/s ⇒
 *    X 3 段 217→**652**（≈599.5）、X 2 段 217→**570**（≈524.1）、X 1 段 217→**489**（≈449.7）；
 *    Y 3 段 108→**326**（≈599.5）、Y 2 段 108→**285**（≈524.1）、Y 1 段 108→**244**（≈448.7）。
 *    ⚠️ 上限 800 仍不受影响（最高 652 < 800，不被钳）。
 * ⏪ 2026-10-11 五改（回退）：用户要求**回退到 2026-10-08 的 400mm/s 那版**：
 *    X 1 段 489→**400**（≈367.8mm/s）、X 2/3 段 570/652→**435**（=400.0mm/s）；
 *    Y 1/2/3 段 244/285/326→**217**（≈399.1mm/s）。上面"四改"的 600/525/450 整体撤回。
 * 🔁 2026-10-11 六改（取消回退）：用户要求**恢复成 600 那一版**（= 上面的"四改"状态）：
 *    X 1 段 400→**489**（≈449.7）、X 2 段 435→**570**（≈524.1）、X 3 段 435→**652**（≈599.5）；
 *    Y 1 段 217→**244**（≈448.7）、Y 2 段 217→**285**（≈524.1）、Y 3 段 217→**326**（≈599.5）。
 *    ⇒ 即 3 段 600 / 2 段 525 / 1 段 450 mm/s。
 * 🔴 2026-10-12 七改：用户要求 **X 最高档 700mm/s、逐级递减 75**（**只改 X，Y 不动**）：
 *    X 1 段 489→**598**（≈549.9）、X 2 段 570→**679**（≈624.4）、X 3 段 652→**761**（≈699.8）；
 *    Y 保持 1/2/3 段 = **244 / 285 / 326**（≈448.7 / 524.1 / 599.5）不变。
 *    ⇒ X 为 3 段 700 / 2 段 625 / 1 段 550 mm/s。取整一律"不上穿目标"。
 *    🎯 **第四/五轮降速的原因已查明（10-01 23:12）：不是脉冲频率问题，而是**
 *       **结构故障 —— X 轴传动齿轮 + 同步带一直抖动/打滑**。
 *       这正好解释"逐次累积漂移"：**编码器在电机轴上，齿轮/同步带打滑闭环看不见**，
 *       主控账本记的是"发出的脉冲" ⇒ 两边都不知道，误差单向累积且不报警。
 *       ⇒ 既已定位到机械，速度撤回原值。⚠️ **修好之前，高速下打滑更严重 ⇒ 漂移会回来。**
 *   加速段全程未受速度档影响 —— 起步频率 398/282/340Hz（三轴 2500mm/s²）独立于此。
 * 🔴 2026-10-16 八改：用户要求 **X 最高档 800mm/s、Y 最高档 650mm/s**：
 *    X 1 段 654→**709**（≈649.9）、X 2 段 736→**790**（≈724.2）、X 3 段 818→**872**（≈799.4）；
 *    Y 1 段 272→**272**（≈498.7）、Y 2 段 313→**313**（≈573.8）、Y 3 段 354→**354**（≈649.0）。
 *    ⇒ X 为 3 段 800 / 2 段 725 / 1 段 650 mm/s；Y 为 3 段 650 / 2 段 575 / 1 段 500 mm/s。
 *    取整一律"不上穿目标"。X 3 段 872RPM 超旧上限 850，`MOTOR_MAX_RPM_X` 抬到 900。
 * ⚠️ `MOTOR_MAX_RPM_X` 现为 **900**，判据 `rpm > max` 才钳，故 872 不被钳；
 *    再往上调档位超过 900 才会被静默钳回 900。
 *    X 各档脉冲频率：709→37.8k、790→42.1k、872→**46.5kHz**。 */
/* 2026-11-25：两臂X/Y按300/500mm分界自动选800/850/900mm/s。
 * 按实际145脉冲/mm、3200脉冲/圈换算RPM=速度×145×60/3200，取整不超过目标。
 * 1段2175RPM=800mm/s；2段2310RPM≈849.66mm/s；3段2446RPM≈899.68mm/s。 */
#define MOTOR_PROD_BASE_RPM_X       2175U    /**< X轴 1 段速 =800mm/s */
#define MOTOR_PROD_BASE_RPM_Y       2175U    /**< Y轴 1 段速 =800mm/s */
/* 兼容保留旧宏名，避免其他代码引用报错 */
#define MOTOR_RPM_Z_UP              MOTOR_RPM_Z
#define MOTOR_RPM_Z_DOWN            MOTOR_RPM_Z
/** @} */

/** @defgroup Motor_Frequency_Limits 电机频率限制
  * @{
  */
/* 轴级最大脉冲频率：
 * - 当前三轴仍统一按 200kHz 保护
 * - 但限制入口已经下沉到底层 Axis_SetSpeed_RPM()/Axis_MovePulses()
 *
 * 兼容提示：
 * - MOTOR_MIN_FREQ_HZ 是历史保留宏，当前主链路并不拿它给 Y 轴做起步限速
 * - Y 轴首版起步频率已单独降到 3500Hz，别把这个宏误解成“所有轴都必须 >=10kHz” */
#define MOTOR_MIN_FREQ_HZ           10000U   /**< 历史保留最小频率口径，当前不作为Y轴起步频率真值 */
#define MOTOR_MAX_FREQ_X_HZ         200000U
#define MOTOR_MAX_FREQ_Y_HZ         200000U
#define MOTOR_MAX_FREQ_Z_HZ         200000U
/* 兼容保留：旧通用频率上限默认按X轴解释。 */
#define MOTOR_MAX_FREQ_HZ           MOTOR_MAX_FREQ_X_HZ
#define MOTOR_DEFAULT_FREQ_HZ       100000U  /**< 默认频率 (100kHz) */
/** @} */

/** @defgroup Ramp_Parameters 梯形加减速参数
  * @{
  */
/* 轴级起步频率（= 梯形斜坡的收尾速度，决定"起步/收尾有多柔和"）：
 * - 这是本项目里真正控制加减速柔和度的旋钮，不是 RAMP_ACCEL_* ！
 * - 斜坡由 David Austin 递推产生；其隐含加速度与 accel 宏无关，**实测**满足：
 *       a ≈ 0.90 * f_start^2   [Hz/s]     （换算: a/3200*60 [RPM/s]）
 *   从 f_start 爬到 f_target 所需脉冲数 ≈ (f_target/f_start)^2。
 *   f_start 越低 → 斜坡越长越柔，且收尾刹停速度 = f_start 对应的线速度。
 *   ⚠️ 早前注释写的 a ≈ f_start^2/2 是错的：实测比例常数约 0.90，不是 0.5
 *      （用 400~3052Hz 多档跑 firmware 同款算法拟合，比值稳定在 0.896~0.898）。
 * - 之前 7000/4500Hz 时 (f_target/f_start)^2 只有 1.6~5，
 *   斜坡 1~27 步就走完，等于"起步即满速、收尾从 120~160mm/s 直接刹停"——这才是抖的来源。
 * - 2026-09-27 现取值：三轴**线加速度统一标定为 2500 mm/s²**（用户要求）。
 *   三轴每毫米脉冲数不同（X 58 / Y 29 / Z 43），要让"mm/s²"一致就必须给三轴不同的起步频率：
 *       a_线 = 0.9*f_start^2 / PPM   →   f_start = sqrt(a*PPM/0.9)
 *   标定值（用 firmware 同款算法逐 Hz 扫出来的，实测误差均 ≤0.2%）：
 *       2026-09-27：X 398Hz→2501、Y 282Hz→2503、Z 340Hz→2495 mm/s²（三轴统一 2500）
 *   标定口径：平均加速度 = (v_target - v_start) / (从起步到达 99% 目标速度的时间)。
 * - 2026-10-16 提速：速度上限提到 X 800 / Y 650 mm/s 后，2500 mm/s² 的加速段行程过长
 *   （X 跑到满速需 460mm，超过 1/2 段行程，档位形同虚设），故把 X/Y/Z 加速度分开提高：
 *       X：2500→**3500** mm/s²（起步频率 398→**475**Hz，实测 3490）
 *       Y：2500→**3500** mm/s²（起步频率 282→**336**Hz，实测 3493）
 *   Z 轴：2500→**3500** mm/s²（起步频率 340→**407**Hz，实测 3494）。取整一律"不上穿目标"。
 * - 下限硬约束：ARR 16位 → f_start >= tim_clk/65536。当前 PSC=19(10MHz) → 153Hz，
 *   Y 的旧336Hz可放下；**若把 PSC 改回9(20MHz)，下限升到305Hz，当前491Hz也可放下**。
 * - 2026-11-25 当前X/Y均为145脉冲/mm，两臂起步频率统一491Hz：
 *       a_线 ≈ 0.9×491²/145 = 1496mm/s²，接近1500；三档速度共用此起步频率。
 *   上述3500mm/s²为旧脉冲当量下的历史标定，Z参数保持原样。 */
#define RAMP_START_FREQ_X_HZ        491U     /**< 两臂X轴：145脉冲/mm，近似加速度1496mm/s² */
#define RAMP_START_FREQ_Y_HZ        491U     /**< 两臂Y轴：145脉冲/mm，近似加速度1496mm/s² */
#define RAMP_START_FREQ_Z_HZ        407U     /**< Z轴起步频率 → 线加速度 3494 mm/s²（2026-10-16 提速：3000→3500，377→407） */
/* 兼容保留：旧通用起步频率默认按X轴解释。 */
#define RAMP_START_FREQ_HZ          RAMP_START_FREQ_X_HZ

/* 减速终点频率（独立于起步频率）：减速收尾刹停速度的下限。
 * 起步频率身兼"加速起点 + 减速终点"两职，拆出独立终点才能在不改加速柔和度下砍掉减速长尾。
 * 值越大 → 减速越早刹停、长尾越短，但到位冲击越大；须满足 起步频率 ≤ 本值 ≤ 目标频率。
 * 🔴 2026-10-23 保守版：X/Z 只小幅抬高（+7%），重点治 Y 长尾（336→400，+19%）。
 *   历史收尾速度：X 8.19→8.79、Y 11.59→13.79、Z 9.47→10.12 mm/s。
 *   2026-11-25：Y终点400→491Hz，与新起步频率匹配；当前X/Y收尾约3.52/3.39mm/s。 */
#define RAMP_DECEL_END_FREQ_X_HZ    510U
#define RAMP_DECEL_END_FREQ_Y_HZ    491U
#define RAMP_DECEL_END_FREQ_Z_HZ    435U
/* 注意：RAMP_ACCEL_* / RAMP_DECEL_* 在本实现里**不是**斜坡斜率，也不等于物理加速度。
 * 它们只通过 accel_pulses = (f_target^2-f_start^2)/(2*accel) 决定"相位切换时刻"
 * （加速段何时结束、减速段从第几个脉冲开始），斜率本身由 Austin 递推决定。
 * 实测：把 X/Y/Z 六个值整体 ×0.5 甚至 ×0.2，速度包络一字不变（三角形行程下
 * accel_pulses = pulses*decel/(accel+decel) 对同倍缩放恒定）。
 * 所以"调加速度"请改上面的 RAMP_START_FREQ_*；这组值保留原值不动。 */
#define RAMP_ACCEL_X                7500U    /**< X轴相位分界参数（非斜率，按距选速口径）2026-10-23 5000→7500 */
/* Y 轴 PPR=3200、PPM=29 */
#define RAMP_ACCEL_Y                9000U    /**< Y轴相位分界参数（非斜率，按距选速口径）2026-10-23 6100→9000 */
#define RAMP_ACCEL_Z                50000U   /**< Z轴历史基准加速度（保留兼容） */
#define RAMP_ACCEL_Z_UNIFIED        15000U   /**< Z轴相位分界参数（统一，非斜率） */
/* 兼容保留旧宏名 */
#define RAMP_ACCEL_Z_UP             RAMP_ACCEL_Z_UNIFIED
#define RAMP_ACCEL_Z_DOWN           RAMP_ACCEL_Z_UNIFIED
#define RAMP_DECEL_X                7700U    /**< X轴相位分界参数（非斜率，保持 accel:decel 比例）2026-10-23 5150→7700 */
#define RAMP_DECEL_Y                9000U    /**< Y轴相位分界参数（非斜率）2026-10-23 6100→9000 */
#define RAMP_DECEL_Z                RAMP_ACCEL_Z
#define RAMP_DECEL_Z_UNIFIED        25000U   /**< Z轴相位分界参数（统一，非斜率） */
/* 兼容保留旧宏名 */
#define RAMP_DECEL_Z_UP             RAMP_DECEL_Z_UNIFIED
#define RAMP_DECEL_Z_DOWN           RAMP_DECEL_Z_UNIFIED
#define RAMP_MAX_PERIOD             65535U   /**< 最大ARR值（16位定时器上限） */
/** @} */

/** @defgroup Motor_Pulse_Limits 电机脉冲限制
  * @{
  */
#define MOTOR_MIN_PULSES            1U       /**< 最小脉冲数 */
#define MOTOR_MAX_PULSES            1000000U /**< 最大脉冲数 */
/** @} */

/* 三路脉冲定时器的"计数时钟"= 定时器内核时钟 / (PSC+1)。
 * 内核：H7 400MHz SYSCLK → APBx /2 = 100MHz → 定时器 x2 = 200MHz（PSC=0 时的口径）。
 * 演进：tim.c 里 TIM1(Z)/TIM4(X)/TIM8(Y) 的 PSC 由 0 → 9（20MHz）→ **19（10MHz）**。
 *   频率(Hz) = tim_clk / (ARR+1)，ARR 16位上限 65535 → 最低可发频率 = tim_clk/65536：
 *     PSC=0  → 200MHz → 3052Hz
 *     PSC=9  →  20MHz →  305Hz
 *     PSC=19 →  10MHz →  153Hz   ← 当前X/Y起步491Hz（近似1500mm/s²），Z起步407Hz，均可放下
 *   注意：任意给定频率对应的 ARR 会随 tim_clk 等比缩放，**输出波形完全一致**，
 *         变的只是"能表示的最低频率"——所以每次都是纯能力扩展，无行为回退。
 *   代价：高端的周期分辨率变粗（200kHz 时 ARR=49），对"只要脉冲边沿"的步进驱动无影响。 */
/** APB2定时器时钟频率 (TIM1/TIM8: 内核200MHz, PSC=19 → 10MHz) */
#define MOTOR_TIM_APB2_CLK          10000000U

/** APB1定时器时钟频率 (TIM4: 内核200MHz, PSC=19 → 10MHz) */
#define MOTOR_TIM_APB1_CLK          10000000U

/** 三路脉冲定时器统一预分频值（必须与 tim.c 里 TIM1/TIM4/TIM8 的 PSC 一致）。
 *  Axis_Init 会在上电时用它强制纠偏，防止 CubeMX 重新生成 tim.c 后 PSC 被复位成 0
 *  —— 那种情况下实际脉冲频率会比命令值高 10 倍，属于会撞机的失效模式
 *  （PSC 与 MOTOR_TIM_APBx_CLK 必须成对改，两处不一致同样是 10 倍级偏差）。 */
#define MOTOR_TIM_PSC               19U

/** @defgroup Lead_Screw_Parameters 丝杆导轨参数
  * @{
  */
/* 各轴等效导程（含机械传动比）
 * 2026-11-18 换规格：X/Y 物理导程 110mm、减速比 5:1 ⇒ 等效导程 22mm/圈（旧 X55/Y110 作废）；Z 未换仍 75mm。 */
#define LEAD_SCREW_PITCH_X_MM       22.0f    /**< X轴等效导程 22mm/圈（2026-11-18 换规格：110/5） */
#define LEAD_SCREW_PITCH_Y_MM       22.0f    /**< Y轴等效导程 22mm/圈（2026-11-18 换规格：110/5） */
#define LEAD_SCREW_PITCH_Z_MM       75.0f    /**< Z轴等效导程 75mm/圈（未换规格） */

/* 各轴每毫米脉冲数 = PULSES_PER_REV / PITCH
 *
 * 这是“位移精度是否保持”的第二真值源：
 * - 驱动器电子齿轮一旦改动，代码侧 PPM 必须同步改
 * - 三轴均 3200 脉冲/圈；现行等效导程 X22mm / Y22mm / Z75mm（2026-11-18 换规格后）
 * - 只要这里与驱动器保持一致，距离换算就不会出错 */
#define PULSES_PER_MM_X             145U     /**< X轴: 3200/22 = 145.45 脉冲/mm，取整 145（2026-11-18；旧 58=3200/55） */
#define PULSES_PER_MM_Y             145U     /**< Y轴: 3200/22 = 145.45 脉冲/mm，取整 145（2026-11-18；旧 29=3200/110） */
#define PULSES_PER_MM_Z             43U      /**< Z轴: 3200/75  = 42.67 脉冲/mm，取整为 43 */
/* 兼容保留旧宏名 */
#define PULSES_PER_MM_Z_DOWN        PULSES_PER_MM_Z
#define PULSES_PER_MM_Z_UP          PULSES_PER_MM_Z

/*
 * Z轴位移补偿（统一，不再区分上下）
 * - 由于没有刹车，上下运动特性一致
 * - 保留基础补偿，但不再分方向
 */
#define Z_MOVE_COMP_SCALE           1.0f     /**< Z轴统一位移补偿比例（无补偿） */
#define Z_MOVE_COMP_OFFSET_MM       0.0f     /**< Z轴统一位移补偿偏置（无补偿） */
/* 兼容保留旧宏名 */
#define Z_MOVE_COMP_DOWN_SCALE      Z_MOVE_COMP_SCALE
#define Z_MOVE_COMP_DOWN_OFFSET_MM  Z_MOVE_COMP_OFFSET_MM
#define Z_MOVE_COMP_UP_SCALE        Z_MOVE_COMP_SCALE
#define Z_MOVE_COMP_UP_OFFSET_MM    Z_MOVE_COMP_OFFSET_MM

/* X轴限位：垂直传送带方向
 * 回零 Phase1 搜索采用“走到传感器触发为止”语义，限位只作最大行程帽，
 * 必须大于任意起始点到传感器的最大距离。
 * 2026-09-30 按现场要求由 ±2000 放宽到 **±4000**（扩大 PICKUP 拦截 X 的可达范围，
 * 同步改了 production_types.h 的 SORTING_AREA_X_MIN/MAX —— 两者取交集，必须同改）。
 * ⚠️ 本值**同时是 X 角落回零的搜索行程帽**（sorting_state_machine.c：
 *    x_home_delta = MIN_POSITION_X_MM - current_x）⇒ 放宽后最坏情况搜索行程由 4m 变 8m，
 *    在 250RPM(229.9mm/s) 下约 34.8s > CORNER_HOME_TIMEOUT_MS(30s)，极端起始位置会触发超时。
 * ⚠️ 它也是 X 唯一的软件防线（普通运动越限返回 MOTOR_INVALID_PARAM，不钳位）：
 *    放宽前请确认机台 X 的真实机械行程确实够用，别把保护拆掉。 */
#define MIN_POSITION_X_MM           -4000.0f /**< X轴最小位置（回零搜索最大行程帽） */
#define MAX_POSITION_X_MM           4000.0f  /**< X轴最大位置 */

/* Y轴限位：沿传送带方向（同 X，Phase1 语义为搜索到传感器为止） */
#define MIN_POSITION_Y_MM           -2000.0f /**< Y轴最小位置 */
#define MAX_POSITION_Y_MM           2000.0f  /**< Y轴最大位置（回零搜索最大行程帽） */

/* Z轴位置窗口（现行约定：正=下降，负=上升，0=上参考点P05触发位置）。
   上界 0 = 上光电限位器：允许上升到上限位，但不许越过；
   下界 +550 = 上参考点向下 550mm。
   注意：Z 参考搜索链（z_ref_ctx.active）对本窗口有豁免，回零/爬行收口不受影响；
   普通运动不看传感器，本窗口是下行唯一软件防线，+550 必须保证仍高于下硬限位/P01 并留有机械余量 */
#define MIN_POSITION_Z_MM           0.0f     /**< Z轴最小位置（上参考点，普通运动不许向上越过） */
#define MAX_POSITION_Z_MM           550.0f   /**< Z轴最大位置（上参考点向下550mm） */
/** @} */

/** @defgroup Motor_Enable_Pins 电机使能（EN）引脚配置
 * 以下 EN 宏为三代机遗留；四代机六轴硬件无 EN 线，Axis_Enable/Disable 只置软件标志。
 * Z 轴无 EN 线（硬件常使能），不参与。
 * 注意：CubeMX(.ioc) 未配置 PD3/PD14，GPIO 初始化在 motor.c 的 Axis_Init 中手工完成，
 *       重新生成代码不会被覆盖。
 * @{ */
#define X_EN_GPIO_Port          GPIOD
#define X_EN_Pin                GPIO_PIN_3
#define Y_EN_GPIO_Port          GPIOD
#define Y_EN_Pin                GPIO_PIN_14
#define MOTOR_EN_ENABLE_LEVEL   GPIO_PIN_SET       /**< 使能=拉高 */
#define MOTOR_EN_DISABLE_LEVEL  GPIO_PIN_RESET     /**< 失能=拉低 */
/** @} */

/** @} */


/* Exported functions prototypes ---------------------------------------------*/

/** @defgroup Motor_Conversion_Functions 单位转换函数（公共工具）
  * @{
  */

/**
  * @brief  角度转脉冲数
  * @param  angle: 角度（度）
  * @retval 脉冲数
  */
uint32_t Angle_To_Pulses(float angle);

/**
  * @brief  圈数转脉冲数
  * @param  revolutions: 圈数
  * @retval 脉冲数
  */
uint32_t Revolutions_To_Pulses(float revolutions);

/**
  * @brief  RPM转频率
  * @param  rpm: 转速（RPM）
  * @retval 频率（Hz，兼容保留，默认按X轴解释）
  */
uint32_t RPM_To_Frequency(uint16_t rpm);

/**
  * @brief  频率转定时器周期值
  * @param  freq_hz: 频率（Hz）
  * @retval 定时器周期值
  */
uint32_t Frequency_To_Period(uint32_t freq_hz, uint32_t tim_clk);

/**
  * @brief  距离转脉冲数
  * @param  distance_mm: 距离（mm）
  * @param  dir: 运动方向
  * @retval 脉冲数
  */
uint32_t Distance_mm_To_Pulses(float distance_mm, Axis_ID_t axis, Motor_Direction_t dir);

/**
  * @brief  估算指定轴完成本次位移所需时间
  * @param  axis: 轴ID
  * @param  distance_mm: 位移距离（mm，必须为非负值）
  * @param  dir: 运动方向
  * @retval 估算时间（ms）
  * @note   只读估算接口，复用底层梯形/三角形参数，不触发真实运动。
  */
uint32_t Axis_EstimateMoveTimeMs(Axis_ID_t axis, float distance_mm, Motor_Direction_t dir);

/** @} */

/* -------------------------------------------------------------------------- */
/*                              Axis层API（多轴支持）                          */
/* -------------------------------------------------------------------------- */

/** @defgroup Axis_Init_Functions Axis层初始化函数
  * @{
  */

/**
  * @brief  初始化指定轴
  * @param  axis: 轴ID (AXIS_X1 或 AXIS_Y1 或 AXIS_Z1)
  * @retval 无
  */
void Axis_Init(Axis_ID_t axis);

/** @} */

/** @defgroup Axis_Enable_Functions Axis层使能控制函数
  * @{
  */

/**
  * @brief  使能指定轴
  * @param  axis: 轴ID
  * @retval 无
  */
void Axis_Enable(Axis_ID_t axis);

/**
  * @brief  禁用指定轴
  * @param  axis: 轴ID
  * @retval 无
  */
void Axis_Disable(Axis_ID_t axis);

/**
  * @brief  检查指定轴是否使能
  * @param  axis: 轴ID
  * @retval 1=已使能, 0=已禁用
  */
uint8_t Axis_IsEnabled(Axis_ID_t axis);

/** @} */

/** @defgroup Axis_Direction_Functions Axis层方向控制函数
  * @{
  */

/**
  * @brief  设置指定轴方向
  * @param  axis: 轴ID
  * @param  dir: 方向 (MOTOR_DIR_CW 或 MOTOR_DIR_CCW)
  * @retval MOTOR_OK 方向写成功；MOTOR_DIR_WRITE_FAIL 方向写入失败（禁止发脉冲）
  */
Motor_Status_t Axis_SetDirection(Axis_ID_t axis, Motor_Direction_t dir);

/** @} */

/** @defgroup Axis_Speed_Functions Axis层速度控制函数
  * @{
  */

/**
  * @brief  设置指定轴转速（RPM）
  * @param  axis: 轴ID
  * @param  rpm: 转速（按轴限幅）
  * @retval 无
  */
void Axis_SetSpeed_RPM(Axis_ID_t axis, uint16_t rpm);

/**
 * @brief  读取指定轴当前目标转速（RPM）
 * @param  axis: 轴ID
 * @retval 当前目标转速
 */
uint16_t Axis_GetSpeed_RPM(Axis_ID_t axis);

/**
 * @brief  设置指定轴的加减速增强标志
 * @param  axis: 轴ID
 * @param  on:   1=加减速×2（长距提速）, 0=原始加减速
 * @retval 无
 * @note   供按距选速策略使用：Axis_MovePulses（实跑）与
 *         Axis_EstimateMoveTimeMs（估时）共用同一标志，保证两者同口径。
 *         回零/慢搜等非生产链路入口必须显式清 0。
 */
void Axis_SetRampBoost(Axis_ID_t axis, uint8_t on);

/**
 * @brief  读取指定轴的加减速/定时器诊断快照（只读，供串口自证）
 * @param  axis: 轴ID
 * @param  out:  输出快照
 * @retval 1=成功, 0=参数非法
 * @note   psc 必须是 9、tim_clk 必须是 20000000。
 *         若 psc 回读到 0，说明 CubeMX 重新生成把 tim.c 的 PSC 改回了 0，
 *         此时实际脉冲频率会是命令值的 10 倍——属于会撞机的失效模式。
 *         （Axis_Init 里有上电强制纠偏，正常不会出现这种情况。）
 */
uint8_t Motor_GetRampDiag(Axis_ID_t axis, Motor_RampDiag_t* out);

/** @} */

/** @defgroup Axis_Motion_Functions Axis层运动控制函数
  * @{
  */

/**
  * @brief  按指定脉冲数移动指定轴
  * @param  axis: 轴ID
  * @param  pulses: 脉冲数
  * @param  dir: 运动方向
  * @retval Motor_Status_t 操作状态
  */
Motor_Status_t Axis_MovePulses(Axis_ID_t axis, uint32_t pulses, Motor_Direction_t dir);
/** Homing-only explicit speed, with ramp and a final state/cancellation check. */
Motor_Status_t Axis_MovePulsesWithSpeed(Axis_ID_t axis, uint32_t pulses,
                                     Motor_Direction_t dir, uint16_t rpm);

/**
  * @brief  以恒速无加减速方式移动指定轴
  * @param  axis: 轴ID
  * @param  pulses: 脉冲数
  * @param  dir: 运动方向
  * @param  rpm: 目标转速（专用慢搜口径，允许低于全局MOTOR_MIN_RPM）
  * @retval Motor_Status_t 操作状态
  * @note   仅供需要“低速且不要梯形起停”的专用场景使用，普通运动仍走 Axis_MovePulses()
  */
Motor_Status_t Axis_MovePulsesConstSpeed(Axis_ID_t axis,
                                         uint32_t pulses,
                                         Motor_Direction_t dir,
                                         uint16_t rpm);

/**
  * @brief  获取指定轴状态
  * @param  axis: 轴ID
  * @retval Motor_State_t 当前状态
  */
Motor_State_t Axis_GetState(Axis_ID_t axis);

/**
  * @brief  获取指定轴当前脉冲计数
  * @param  axis: 轴ID
  * @retval 已发送的脉冲数
  */
uint32_t Axis_GetCurrentPulses(Axis_ID_t axis);

/**
  * @brief  停止指定轴（正常停止）
  * @param  axis: 轴ID
  * @retval 无
  */
void Axis_Stop(Axis_ID_t axis);

/**
  * @brief  紧急停止指定轴
  * @param  axis: 轴ID
  * @retval 无
  */
void Axis_EmergencyStop(Axis_ID_t axis);

/** @} */

/** @defgroup Axis_Callback_Functions Axis层回调函数
  * @{
  */

/**
  * @brief  注册指定轴运动完成回调函数
  * @param  axis: 轴ID
  * @param  cb: 回调函数指针，参数为完成的轴ID
  * @retval 无
  */
void Axis_RegisterCallback(Axis_ID_t axis, void (*cb)(Axis_ID_t));

/**
  * @brief  冻结轴的当前进度(用于急停)
  * @param  axis: 轴ID
  * @param  current_pulses: 输出当前脉冲数
  * @param  target_pulses: 输出目标脉冲数
  * @retval 1=有运动中的任务, 0=空闲
  */
uint8_t Axis_FreezeProgress(Axis_ID_t axis, uint32_t* current_pulses, uint32_t* target_pulses);

/* Override the ramp profile for the next trapezoidal move only. */
void Axis_SetRampProfileOverride(Axis_ID_t axis, uint32_t accel, uint32_t decel);
void Axis_ClearRampProfileOverride(Axis_ID_t axis);

/** @} */

/* -------------------------------------------------------------------------- */
/*                              定时器回调函数                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief  六轴脉冲计数回调（由 HAL_TIM_PeriodElapsedCallback 按 Instance 分发）
 * @note   一条定时器只服务一条轴；TIM8/TIM13 共享 IRQn，但 ARR 各自独立。
 *         TIM4 已改作传送带脉冲，不再挂任何轴回调。
 */
void Motor_TIM16_Callback(void);   /* 臂1 X */
void Motor_TIM17_Callback(void);   /* 臂2 X */
void Motor_TIM8_Callback(void);    /* 臂1 Y */
void Motor_TIM13_Callback(void);   /* 臂2 Y */
void Motor_TIM3_Callback(void);    /* 臂1 Z */
void Motor_TIM14_Callback(void);   /* 臂2 Z */

/* -------------------------------------------------------------------------- */
/*                              传送带驱动                                    */
/* -------------------------------------------------------------------------- */

/**
  * @brief  按上位机指令应用传送带速度/方向（四代机 TIM4_CH1 脉冲频率，无使能线）
  * @param  direction_code: 0=停止, 1=正转, 2=反转
  * @param  speed_mm_s: 目标带速 (mm/s)，取绝对值使用
  * @note  仅供已校验的上位机 0x40 路径调用；同方向改速不重复写方向。
  * @retval HAL_OK 方向已校验（或已停止）；HAL_ERROR 校验/写入失败，禁止启动
  */
HAL_StatusTypeDef Conveyor_Apply(uint8_t direction_code, float speed_mm_s);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
