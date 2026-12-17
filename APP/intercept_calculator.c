/**
  ******************************************************************************
  * @file           : intercept_calculator.c
  * @brief          : 拦截点计算模块实现
  ******************************************************************************
  * @attention
  *
  * 本模块实现样品拦截点的计算：
  * - 样品位置追踪（时间补偿算法）
  * - 最优拦截点计算
  * - 可达性判断
  *
  * 算法说明：
  * 1. 收到样品数据时，记录初始Y坐标：Y_initial = -(camera_offset)（Y-侧入口前）
  * 2. 计算样品当前Y位置：Y_current = Y_initial + V_belt * elapsed_time（Y-→Y+递增）
  * 3. 检查是否进入分拣区域：Y_current >= SORTING_AREA_Y_MIN
  * 4. 检查是否已离开：Y_current > SORTING_AREA_Y_MAX
  * 5. 计算机械手到达各Y位置所需时间
  * 6. 找到机械手能先于样品到达的最优拦截点
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "intercept_calculator.h"
#include "production_motor.h"
#include "motor.h"
#include <math.h>
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

/* Private defines -----------------------------------------------------------*/
/* ⚠ 2026-11-12：原两个宏（−8 / +58）从 .c 移到 intercept_calculator.h 公开，
 * 供 sorting_state_machine.c 复刻同一套取料点公式（.c 内宏对其它文件不可见）。
 * ⚠ 2026-11-21：两者在公式里是**相加**关系（净 +50），现已**合并为按臂净补偿**，
 * 由 intercept_calculator.h 的 `Intercept_GetXCompensationMm(arm)` 提供；
 * 2026-11-21 17:40 曾将两臂均置 **0.0f**（零基线，合并前净值为 +50）；该值已由下方当前配置覆盖。
 * 下面是这两个值的历史调参依据，保留备查；文中 "−8 + 补偿" 现等价于"净补偿"，
 * 而 "补偿 58 / 43 / 28…" 指的是当时的**补偿分量**（不含 −8）。上电默认值见 g_x_comp_mm[]，运行值可由工程维护修改。 */

/** 吸盘中心与视觉基准的固定偏差（机械尺寸） */

/** **取料落点的现场补正**（只作用于取料/拦截点 X，不影响放置——放置 X 来自 zone_manager 区域表）。
 *  ⚠️ 2026-11-21：本段描述的是"净补偿 = (−8) + 本值"里的后者；两者现已合并为一个按臂量，
 *    下文出现的 "+58 / 43 / 28" 等历史值请按"当时的补偿分量"理解，不是现行净补偿。
 *  2026-10-01 现场调参轨迹（**方向先报反过一次，注意看这条**）：
 *    ① 40：现场说"从放料区到物体上方这一程 X 走少了 10mm" ⇒ 先按 **−X** 改到 30
 *    ② 现场更正"**方向说反了**"，实际要往 **+X**："在现基础上反方向偏 15mm" ⇒ 30 + 15 = **45**
 *    ③ 现场"抓取 x 轴再靠里面 8mm" ⇒ 45 + 8 = **53**
 *    ④ 现场"再靠里面 10mm" ⇒ 53 + 10 = **63**
 *    ⑤ 现场"改成 x **靠外 20mm**" ⇒ 63 − 20 = **43**。
 *    ⑥ 2026-10-12 现场"从放料区移到目标时 X **多走约 15mm**" ⇒ 先按 43 − 15 = **28**
 *       🚨 实测**偏得更多** ⇒ **方向又反了**（和 ② 那次一样）。改反方向：43 + 15 = **58** —— 这就是本值。
 *  ⇒ 取料点X = 机台X + (−8) + **本值** = −视觉X + 363.5 − 8 + 58 = **−视觉X + 413.5**
 *    （相对校准基准 363.5 的净取料补偿 = **+50**）
 *    🔴 2026-11-18：视觉原点已改 0，上式按新值应为 −视觉X + 0 − 8 + 58 = **−视觉X + 50**；
 *       上方 363.5 的推导是补偿量 58 的历史溯源，保留不改。
 *    🔴 2026-11-21：(−8) 与 (+58) 合并为按臂净补偿（合并净值 +50）；
 *       **同日 17:40 两臂曾置 0**（零基线待标定），后续按臂值见下方当前配置。
 *  轨迹：40 → 30（方向报反，作废）→ 45 → 53 → 63 → 43 → 28（方向又反，作废）→ **58（合并前补偿分量）**。
 *  🚨 **重要提醒：③④⑤ 都是在给 X 轴"逐次靠外漂移"来回试凑**，不是真正的补偿量。
 *     现场实测：**第一颗能到目标点，连续抓取后逐渐"靠外"（−X）偏离**（雷赛闭环步进）。
 *     ⇒ 漂移是**累积**的，固定偏移量只能各打各的补丁；**根治要先定漂移源**（见 MEMORY §7 第 6 条）：
 *       接口丢脉冲（固件侧已降速）/ 驱动器未真正闭环或报警未接回 / 传动打滑。
 *     ⚠️ 一旦漂移源查清并解决，本值**需要重新标定**。
 *  ⚠️ 每一次改动都只是"整条取料落点沿 X 平移"，不影响放置点、不影响拦截 Y、不影响时序。
 *  ⚠️ 判定方向的小抄（**注：换算方向实测已两次报反，别只信小抄**）：
 *       命名口径：**−X = 靠近分拣区 = "靠外"；+X = 远离分拣区 = "靠里面"**。
 *    🚨 但"调值 → 落点偏移"的实际换算是 **1:1 且有效斜率 = −1**（实测标定）：
 *       43 ⇒ 偏 +15mm；28 ⇒ 偏得更多（约 +30mm）⇒ 零点（不偏）在 **本值 = 58**。
 *       ⇒ **以后调这个值：改 1mm = 落点移 1mm；一次只动 15mm 左右，并记下实测方向。** */

/* 视觉X → 机台X 换算：视觉X 与机台X **同相**，直接使用（2026-11-18 去负号）。
 * 机台X = 视觉X + VISION_X_ORIGIN_OFFSET_MM
 *
 * 🔴 2026-11-18 现行值 = 0.0（电气未接、A1/A2 未标定，先按原点 0 走）。下面整段 09-30
 *    两点标定推导（363.5 及其取料公式）均为**历史溯源**，仅供日后重标参考，不代表当前值。
 *    ⚠️ 该整段推导基于旧"反相"口径（机台X = −视觉X + …），11-18 去负号后现行公式为
 *       `机台X = 视觉X + OFFSET`，下文所有 −视觉X 均为历史。
 *
 * ★ 2026-09-30 现场两点标定（历史取值 363.5 的来源，务必保留）
 *   ① 基准 = **回零后 X 零点**（现场读数直接就是机台X，不是米尺某个边）：
 *        带子最左 −33cm、最右 +34cm ⇒ 机台X ∈ [−330, +340]，宽 670mm（**带子居中于 X=0**）
 *        旁证：角落限位在 机台X = −CORNER_HOME_OFFSET_X_MM = −350，
 *              正好落在带子左边缘外 20mm ⇒ 自洽 ✓
 *        ⚠️ 【历史值】此处 −350 系 09-30 旧标定（当时宏=350）；宏值其后改 300，
 *           2026-11-18 又改 **900**（sm.h:67，回零位置待实测）。整段 09-30 推导仅作溯源，
 *           现行角零点以 sm.h:67 为准，重标时一并核。
 *   ② 实测两点：视觉X=182 → 机台X 21.5cm = **+215**
 *              视觉X=649 → 机台X −25.5cm = **−255**
 *   ③ 纯取反（斜率锁定 −1）最小二乘 ⇒ **机台X = −视觉X + 363.5**（两点残差各 ±1.5mm）
 *      为什么斜率用 −1 而不是两点拟合出的 −1.00642：
 *      斜率 −1 时带子两端恰好对应视觉X 的 670mm 跨度（= 带子实际宽度 74−7cm），
 *      说明视觉X 与物理尺寸是 1:1 的；用 −1.00642 反而引入 0.6% 尺度差。
 *      （若上机后实测发现"越靠带子边缘越偏"的系统性趋势，再考虑加斜率系数。）
 *   ⇒ **取料点X = 机台X + (−8) + 补偿 = −视觉X + 363.5 − 8 + 43 = −视觉X + 398.5**
 *     （补偿 40 → 30 → 45 → 53 → 63 → **43**；详见上面 `INTERCEPT_X_COMPENSATION_MM` 的注释）
 *   ⇒ 带子（机台X ∈ [−330,+340]）对应的**视觉X 窗口 = [23.5, 693.5]**
 *     （注：早前这里写的 [55.5,725.5] 是拿"取料点"公式算的，多了那 32mm 的取料补偿，
 *       口径应为**物体的机台位置**，故按 机台X = −视觉X + 363.5 重算。）
 *
 * ⚠️ 曾误算成 1168.5（按"米尺 = 机台X + 40cm"那个反向基准）。教训：**不要把"放置区 X
 *    必须在带子范围内"当作旁证** —— 放置区（区域表当时 650/950，11-21 重排为 580/880，
 *    11-22 外移 320 后为 900/1200，见 zone_manager.c）是带子外侧的料框，本来就在带外，
 *    那次交叉验证的前提是错的。带子是否居中，只能靠现场实测的带子左右边缘机台坐标来判断。
 * 历史：350 → 380（2026-08）→ 500（09-28）→ 120（09-30）→ 0 → 1168.5（误，同日作废）→ 363.5（09-30 两点标定值）
 * ⚠️ 只挪"抓"的位置，不影响 MOVE/PLACE（放置点来自 zone_manager.c 固定区域表，**X = 900/1200**，机台系）。
 *    若现场发现"抓"和"放"都整体偏了同一个量，那是机台零点问题（该动回零的
 *    CORNER_HOME_OFFSET_X_MM），不是这里。
 *
 * 🔴 2026-11-18 现场改值：363.5 → 0.0（用户指令）。原因：电气未接好，A1/A2 坐标标定无法进行，
 *    先按视觉原点 0 走（机台X = 视觉X）。上方 09-30 两点标定推导为历史溯源，暂保留。
 *    🔴 2026-11-18 去负号：视觉侧与机台X 已同相，换算改为 `机台X = 视觉X + OFFSET`
 *       （ic.c:505 去掉 `-`）。原题"把负号去掉后臂1臂2才对齐"。
 *    电气接通、A1/A2 标定完成后必须按实测重标本值，并同步核对 A5 半宽（sm.c:129）。 */
#define VISION_X_ORIGIN_OFFSET_MM   0.0f

/* Private variables ---------------------------------------------------------*/

/* 取料点 X 净补偿（按臂）
 * 原 `SAMPLE_PICKUP_X_OFFSET_MM`(−8) 与 `INTERCEPT_X_COMPENSATION_MM`(+58) 合并，
 * 合并前的净值为 +50（−8 + 58）。
 * 历史：2026-11-21 17:40 两臂曾置 0 作为零基线；当前上电默认值为臂1 0mm、臂2 -5mm。
 * 现场测出两臂差异后只改对应那一行；调值方向见上方历史注释（1:1 反向，先实测验向）。 */
static float g_x_comp_mm[ARM_COUNT] = {
   0.0f,   /* 臂1：取料点 X 净补偿，工程维护可修改 */
   -5.0f,  /* 臂2：取料点 X 净补偿，工程维护可修改 */
};
/*吸盘往右偏改大*/
/**
  * @brief  取指定臂的取料点 X 净补偿 (mm)
  * @param  arm: 臂号（0=臂1，1=臂2），越界兜底回臂1
  * @note   用函数而不是数组宏：避免 arm 表达式被求值两次，且供 sorting_state_machine.c
  *         复刻同一套取料点公式时直接调用（.c 内 static 数组对外不可见）。
  */
float Intercept_GetXCompensationMm(uint8_t arm) {
    return g_x_comp_mm[(arm < ARM_COUNT) ? arm : 0U];
}

void Intercept_SetXCompensationMm(uint8_t arm, float compensation_mm) {
    if (arm < ARM_COUNT && isfinite(compensation_mm) &&
        compensation_mm >= -200.0f && compensation_mm <= 200.0f) {
        g_x_comp_mm[arm] = compensation_mm;
    }
}

/** @brief 摄像头偏移量 (mm) */
static float g_camera_offset_mm = DEFAULT_CAMERA_OFFSET_MM;

/** @brief 传送带速度 (mm/s) */
static float g_conveyor_speed = DEFAULT_CONVEYOR_SPEED;

/** @brief 机械手X轴速度 (mm/s，兼容旧接口保留) */
static float g_gripper_speed_x = DEFAULT_GRIPPER_SPEED_X;

/** @brief 机械手Y轴速度 (mm/s，兼容旧接口保留) */
static float g_gripper_speed_y = DEFAULT_GRIPPER_SPEED_Y;

/** @brief 机械手Z轴速度 (mm/s) - 保留用于未来扩展 */
static float g_gripper_speed_z = DEFAULT_GRIPPER_SPEED_Z;

/* Z轴下降时间不再用静态变量缓存：由 Intercept_GetZDescentTimeMs() 实时按电机参数估算 */

/** @brief 全局样品序列号 */
static uint16_t g_sample_sequence = 0;

/* Private function prototypes -----------------------------------------------*/
static uint32_t GetPickupLeadTimeMs(void);
static uint32_t EstimateAxisMoveTimeMs(Axis_ID_t axis, float from_mm, float to_mm);

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化拦截计算器
  */
void Intercept_Init(void) {
    g_camera_offset_mm = DEFAULT_CAMERA_OFFSET_MM;
    g_conveyor_speed = DEFAULT_CONVEYOR_SPEED;
    g_gripper_speed_x = DEFAULT_GRIPPER_SPEED_X;
    g_gripper_speed_y = DEFAULT_GRIPPER_SPEED_Y;
    g_gripper_speed_z = DEFAULT_GRIPPER_SPEED_Z;

    /* 消除未使用变量警告 - Z轴速度保留用于未来扩展 */
    (void)g_gripper_speed_z;
}

/**
  * @brief  设置摄像头偏移量
  */
void Intercept_SetCameraOffset(float offset_mm) {
    if (offset_mm >= 0.0f) {
        g_camera_offset_mm = offset_mm;
    }
}

/**
  * @brief  获取摄像头偏移量
  */
float Intercept_GetCameraOffset(void) {
    return g_camera_offset_mm;
}

/**
  * @brief  设置传送带速度
  * @param  speed: 传送带速度 (mm/s)，有效范围 1~500 mm/s
  */
void Intercept_SetConveyorSpeed(float speed) {
    if (speed >= MIN_CONVEYOR_SPEED && speed <= MAX_CONVEYOR_SPEED) {
        g_conveyor_speed = speed;
    }
}

/**
  * @brief  获取传送带速度
  */
float Intercept_GetConveyorSpeed(void) {
    return g_conveyor_speed;
}

/**
  * @brief  设置机械手X轴速度
  */
void Intercept_SetGripperSpeedX(float speed) {
    if (speed > 0.0f) {
        g_gripper_speed_x = speed;
    }
}

/**
  * @brief  设置机械手Y轴速度
  */
void Intercept_SetGripperSpeedY(float speed) {
    if (speed > 0.0f) {
        g_gripper_speed_y = speed;
    }
}

/**
  * @brief  设置机械手XY轴速度
  */
void Intercept_SetGripperSpeedXY(float speed) {
    if (speed > 0.0f) {
        g_gripper_speed_x = speed;
        g_gripper_speed_y = speed;
    }
}

/**
  * @brief  设置机械手Z轴速度
  */
void Intercept_SetGripperSpeedZ(float speed) {
    if (speed > 0.0f) {
        g_gripper_speed_z = speed;
    }
}

/**
  * @brief  设置Z轴下降时间（已废弃，保留仅为兼容旧调用链）
  * @note   下降时间改由 Intercept_GetZDescentTimeMs() 按电机真实参数自动估算，
  *         手工配置（旧默认 4200ms）远大于物理真实值（~300ms），不再生效
  */
void Intercept_SetZDescentTimeMs(uint16_t time_ms) {
    (void)time_ms;
}

/**
  * @brief  获取Z轴下降时间（自动估算）
  * @retval Z轴下降 PICKUP_FIXED_DESCENT_MM 所需时间 (ms)，
  *         复用电机真实运动链参数（RPM/加减速/起步频率），与 Axis_EstimateMoveTimeMs 同口径
  */
uint16_t Intercept_GetZDescentTimeMs(void) {
    /* Z 轴不参与按距选速，此调用对 Z 轴为空操作（保留以与 X/Y 估时入口对称）；
     * 估时直接使用 Z 轴当前基准速度+原加减速，与实跑同口径 */
    Production_Motor_SelectMoveSpeedPolicy(MOTOR_AXIS_Z1, PICKUP_FIXED_DESCENT_MM);
    return (uint16_t)Axis_EstimateMoveTimeMs(AXIS_Z1, PICKUP_FIXED_DESCENT_MM, MOTOR_DIR_CW);
}

/**
  * @brief  将样品位置按指定传送带速度推进到目标时刻
  * @note   这是最底层的“传送带时间补偿”原语。
  *         队列里的待处理样品、状态机里的 current_sample 都靠它推进，只是推进时机不同。
  *         设计上要求外层在一个统一时刻批量推进，别让各模块自己偷偷补时间，
  *         不然同一颗样品在不同账本里的 current_y 很容易越算越分裂。
  */
void Intercept_AdvanceSampleToTime(
    SampleData_t* sample,
    float conveyor_speed,
    uint32_t current_time_ms
) {
    float elapsed_time_s;

    if (sample == NULL) {
        return;
    }

    if (current_time_ms <= sample->last_update_tick_ms) {
        return;
    }

    elapsed_time_s = (float)(current_time_ms - sample->last_update_tick_ms) / 1000.0f;
    sample->current_y_mm += conveyor_speed * elapsed_time_s;
    sample->last_update_tick_ms = current_time_ms;
}

/**
  * @brief  计算样品当前Y坐标
  */
float Intercept_GetSampleCurrentY(const SampleData_t* sample, uint32_t current_time_ms) {
    (void)current_time_ms;

    if (sample == NULL) {
        return SORTING_AREA_Y_MAX + 1.0f;  /* 返回一个无效值 */
    }

    return sample->current_y_mm;
}

/**
  * @brief  检查样品是否已进入分拣区域
  */
uint8_t Intercept_IsInSortingArea(float current_y) {
    return (current_y >= SORTING_AREA_Y_MIN) ? 1 : 0;
}

/**
  * @brief  检查样品是否已离开分拣区域（应舍弃）
  */
uint8_t Intercept_ShouldDiscard(float current_y) {
    return (current_y > SORTING_AREA_Y_MAX) ? 1 : 0;
}

/**
  * @brief  计算机械手到达指定位置所需时间
  * @note   X/Y 按并行轴处理，总耗时取较慢轴。
  *         这很关键，因为当前机械手不是“先X后Y”的串行路径规划。
  *         返回值的含义是“XY 都已到位、可开始后续动作”的最早时刻。
  */
uint32_t Intercept_CalculateMoveTime(float from_x, float from_y, float to_x, float to_y) {
    uint32_t time_x = EstimateAxisMoveTimeMs(AXIS_X1, from_x, to_x);
    uint32_t time_y = EstimateAxisMoveTimeMs(AXIS_Y1, from_y, to_y);

    /* XY并行运动，整体耗时取较慢的轴 */
    return (time_x > time_y) ? time_x : time_y;
}

/**
  * @brief  计算样品到达指定Y坐标所需时间
  * @note   这里默认样品会继续按当前皮带速度匀速往 Y+ 方向运动，
  *         不考虑中途再次改速；改速后的重规划由状态机外层负责触发。
  *         current_time_ms 目前不直接参与计算，是因为 sample->current_y_mm
  *         在进入这里前就应该已经被推进到“当前时刻”的口径。
  */
uint32_t Intercept_CalculateSampleArrivalTime(
    const SampleData_t* sample,
    uint32_t current_time_ms,
    float target_y
) {
    (void)current_time_ms;

    if (sample == NULL) {
        return 0;
    }

    /* 获取样品当前Y坐标 */
    float current_y = sample->current_y_mm;

    /* 如果样品已经过了目标位置（Y+方向：current_y >= target_y 说明已越过） */
    if (current_y >= target_y) {
        return 0;
    }

    /* 计算需要移动的距离 */
    float distance = target_y - current_y;

    /* 计算所需时间（秒） */
    float time_s = distance / g_conveyor_speed;

    /* 转换为毫秒 */
    return (uint32_t)(time_s * 1000.0f);
}

/**
  * @brief  计算最优拦截点
  * @note   这段算法别硬理解成“求数学最优解”，它本质是工程化搜索：
  *         在合法规划边界内，找一个机械手来得及、且等待时间最短的拦截点。
  *         plan->eta_ms 记录的是“样品到达拦截点”的 ETA，
  *         上层再结合当前流程状态决定什么时候启动下抓/吸附。
  */
uint8_t Intercept_Calculate(
    const SampleData_t* sample,
    uint32_t current_time_ms,
    float gripper_x,
    float gripper_y,
    uint8_t arm,
    InterceptPlan_t* plan
) {
    if (sample == NULL || plan == NULL) {
        return 3;
    }

    /* 初始化输出 */
    plan->intercept_x = 0;
    plan->intercept_y = 0;
    plan->eta_ms = 0;
    plan->reachable = 0;

    /* 获取样品当前Y坐标 */
    float sample_current_y = Intercept_GetSampleCurrentY(sample, current_time_ms);

    /* 未进入分拣区（y<0）也允许规划：拦截点会被搜索循环钳到入口侧（y≥0），
       机械手提前开到位等样品（预置位等待策略） */

    /* 检查是否已离开分拣区域 */
    if (Intercept_ShouldDiscard(sample_current_y)) {
        return 2;  /* 样品已离开 */
    }

    /*
     * 规划边界 = 样品跟踪区域 与 电机软件限位 的交集。
     * 这条边界非常重要：
     * - 样品可以继续存在于更大的“跟踪区域”里
     * - 但机械手真正允许下发的拦截点，必须被真实机械行程夹住
     */
    const float planning_x_max = (SORTING_AREA_X_MAX < MAX_POSITION_X_MM)
                                 ? SORTING_AREA_X_MAX
                                 : MAX_POSITION_X_MM;
    const float planning_x_min = (SORTING_AREA_X_MIN > MIN_POSITION_X_MM)
                                 ? SORTING_AREA_X_MIN
                                 : MIN_POSITION_X_MM;
    const float planning_y_max = (SORTING_AREA_Y_MAX < MAX_POSITION_Y_MM)
                                 ? SORTING_AREA_Y_MAX
                                 : MAX_POSITION_Y_MM;
    const float planning_y_min = (SORTING_AREA_Y_MIN > MIN_POSITION_Y_MM)
                                 ? SORTING_AREA_Y_MIN
                                 : MIN_POSITION_Y_MM;

    /* 只补偿下抓样品的实际拦截X，不改上位机原始坐标账本。
     * 2026-11-21：原 (−8) 与 (+58) 已合并为按臂净补偿，见 Intercept_GetXCompensationMm()。 */
    float intercept_x = sample->camera_x + Intercept_GetXCompensationMm(arm);

    /* 限制X坐标在机械手真实可达范围内 */
    if (intercept_x > planning_x_max) {
        intercept_x = planning_x_max;
    } else if (intercept_x < planning_x_min) {
        intercept_x = planning_x_min;
    }

    /*
     * 计算最优拦截Y坐标
     * 策略：在所有可达点中，选择等待时间最短的拦截点。
     * 翻成人话就是：
     * - 不是越靠上游越好
     * - 也不是只要能抓到就行
     * - 而是尽量晚到位，但必须还能留够 XY 位移 + Z 下压前置时间 + 安全裕量
     */
    float search_start_y = sample_current_y;
    if (search_start_y < planning_y_min) {
        search_start_y = planning_y_min;
    }
    if (search_start_y > planning_y_max) {
        return 3;  /* 样品已越过机械手不可达区域 */
    }

    float best_intercept_y = planning_y_min;  /* 默认最下边界 */
    uint32_t best_eta = 0xFFFFFFFF;
    uint32_t best_wait_margin = 0xFFFFFFFF;
    uint8_t found = 0;

    /* 搜索步长 (mm)
     * 当前按 10mm 粒度离散搜索，属于典型“够用优先”的工程口径，
     * 没去做连续优化求极值那套花活。 */
    const float search_step = 10.0f;
    const uint32_t safety_margin_ms = 100U;
    const uint32_t pickup_lead_time_ms = GetPickupLeadTimeMs();
    const uint32_t gripper_arrival_time_x = EstimateAxisMoveTimeMs((Axis_ID_t)AxisOf(arm, MOTOR_AXIS_X1), gripper_x, intercept_x);

    /* 从样品当前位置一路往上游扫（Y+方向）：
     * 谁先满足"机械手来得及且等待最短"，就优先拿谁。
     * 这样做的好处是简单、稳，坏处是精度受 search_step 限制，但对当前设备够用了。 */
    for (float test_y = search_start_y; test_y <= planning_y_max; test_y += search_step) {
        /* 计算样品到达此Y坐标所需时间 */
        uint32_t sample_arrival_time = Intercept_CalculateSampleArrivalTime(sample, current_time_ms, test_y);

        /* 计算机械手到达此位置所需时间 */
        uint32_t gripper_arrival_time_y = EstimateAxisMoveTimeMs((Axis_ID_t)AxisOf(arm, MOTOR_AXIS_Y1), gripper_y, test_y);
        uint32_t gripper_arrival_time = (gripper_arrival_time_x > gripper_arrival_time_y)
                                        ? gripper_arrival_time_x
                                        : gripper_arrival_time_y;

        /*
         * 检查机械手是否能先于样品到达，并为后续Z轴松闸/下降预留提前量。
         */
        if (gripper_arrival_time + pickup_lead_time_ms + safety_margin_ms <= sample_arrival_time) {
            uint32_t wait_margin_ms = sample_arrival_time -
                                      (gripper_arrival_time + pickup_lead_time_ms);

            /*
             * 选择等待时间最短的点；若等待时间相同，优先更靠近当前样品的位置，
             * 避免无意义地把机械手留在更下游位置。
             */
            if (!found ||
                wait_margin_ms < best_wait_margin ||
                (wait_margin_ms == best_wait_margin && test_y < best_intercept_y)) {
                best_intercept_y = test_y;
                best_eta = sample_arrival_time;
                best_wait_margin = wait_margin_ms;
                found = 1;
            }
        }
    }

    if (!found) {
        return 3;  /* 不可达 */
    }

    /* 填充输出 */
    plan->intercept_x = (int16_t)intercept_x;
    plan->intercept_y = (int16_t)best_intercept_y;
    plan->eta_ms = best_eta;
    plan->reachable = 1;

    return 0;
}

/**
  * @brief  创建样品数据（设置初始Y坐标）
  */
void Intercept_CreateSampleData(
    SampleData_t* sample,
    uint8_t zone_id,
    float camera_x,
    uint8_t orientation_flag,
    uint32_t timestamp_ms
) {
    if (sample == NULL) {
        return;
    }

    sample->zone_id = zone_id;
    /* 横板=0 / 竖板=1：只有 1 才需要 PF12 转动控制与 3s 下压提前量补偿 */
    sample->orientation_flag = (orientation_flag != 0U) ? 1U : 0U;
    /* 视觉X换算到机台坐标系：视觉X与机台X同相，直接使用（不再取反），再加视觉原点偏移 */
    sample->camera_x = camera_x + VISION_X_ORIGIN_OFFSET_MM;
    /* 初始Y坐标 = -(摄像头偏移量)：样品从Y-侧进入，相机在分拣区入口前 O 处（O=DEFAULT_CAMERA_OFFSET_MM） */
    sample->initial_y = (int16_t)(-(g_camera_offset_mm));
    sample->timestamp_ms = timestamp_ms;
    sample->current_y_mm = (float)sample->initial_y;
    sample->last_update_tick_ms = timestamp_ms;

    /* 分配序列号（临界区保护，防止任务切换并发） */
    taskENTER_CRITICAL();
    sample->sequence_number = g_sample_sequence++;
    taskEXIT_CRITICAL();

    sample->status = SAMPLE_STATUS_PENDING;
}

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  获取吸附动作提前量（ms）
  * @note   提前量 = Z轴下降时间（自动估算）。Z轴无抱闸、始终使能，无松闸等待。
  *         不把 XY 移动时间塞进这里，是因为 XY ETA 在规划阶段已经单独核算过了；
  *         这里专门表达“到位后，下抓前还得再预留多少时间”。
  */
static uint32_t GetPickupLeadTimeMs(void) {
    return (uint32_t)Intercept_GetZDescentTimeMs();
}

/* ================= X/Y ?????(??"????"??) =================
 * ??:? Axis_EstimateMoveTimeMs ? RAMP_ACCEL ?(?????)??
 *       ?????,?????? 2~5 ? ? ???????? ? ???
 *       ????? 3~4 ??
 * ???????"????"??(???? + ?? + ??????),
 * ???? motor.h ????,???????? +2~+31ms(???:
 * ??????,????)?
 * ????:? X/Y(??????)?Z ??????(??????
 * ???????,????)?
 * ?? ??:?? RAMP_START_FREQ_* / ????? / RAMP_ACCEL-DECEL ??,
 *       ?????????????(motor.c / ISR)???????? */
#define EST_SAFETY_MARGIN_MS   30U   /* ???:?? 30ms ???,?? 0~50 */

static uint32_t EstimateXyMoveTimeMs(Axis_ID_t axis, float distance_mm) {
    float ppm;          /* ?????? */
    float f_start;      /* ???? Hz(??????) */
    float a_real;       /* ??????? mm/s� � 0.9�f_start� / ppm */
    float v_start;      /* ????? mm/s */
    float v_tier;       /* ????? mm/s */
    float d_acc;        /* ??????????? mm */
    float t_total_s;    /* ??? s */
    uint16_t rpm;

    if (MotorIsXAxis((MotorAxis_t)axis)) {
        ppm     = (float)PULSES_PER_MM_X;
        f_start = (float)RAMP_START_FREQ_X_HZ;
    } else if (MotorIsYAxis((MotorAxis_t)axis)) {
        ppm     = (float)PULSES_PER_MM_Y;
        f_start = (float)RAMP_START_FREQ_Y_HZ;
    } else {
        return 0U;      /* 非 X/Y 轴 */
    }

    rpm = Axis_GetSpeed_RPM(axis);   /* 取当前档位转速，与 SelectMoveSpeedPolicy 口径一致 */
    if (rpm == 0U) {
        return 0U;
    }

    a_real  = 0.9f * f_start * f_start / ppm;
    v_start = f_start / ppm;
    /* ????? = RPM � 3200(??/?) � 60 � ?????? */
    v_tier  = (float)rpm * (3200.0f / 60.0f) / ppm;

    if (v_tier <= v_start) {
        t_total_s = distance_mm / v_tier;
    } else {
        d_acc = v_tier * v_tier / (2.0f * a_real);
        if (distance_mm <= 2.0f * d_acc) {
            /* ???:??????? �� ????(???? + ????) */
            float v_peak = sqrtf(v_start * v_start +
                                 2.0f * a_real * distance_mm * 0.5f);
            t_total_s = 2.0f * (v_peak - v_start) / a_real;
        } else {
            /* ???:??? + ??? + ???????
             * (?????????????????�??/2 ? ??�L/v_tier,
             *   ???? RAMP_ACCEL/DECEL ????????????) */
            t_total_s = (v_tier - v_start) / a_real
                      + (distance_mm * 0.5f - d_acc) / v_tier
                      + distance_mm / v_tier;
        }
    }

    return (uint32_t)(t_total_s * 1000.0f + 0.5f) + EST_SAFETY_MARGIN_MS;
}

/**
  * @brief  估算单轴完成本次位移所需时间
  * @note   这里统一复用底层电机参数，避免拦截层再维护一套独立经验速度。
  *         from/to 用物理坐标毫米表示，方向在这里现算；
  *         这样上层规划永远只管坐标，不需要掺和电机正反转口径。
  */
static uint32_t EstimateAxisMoveTimeMs(Axis_ID_t axis, float from_mm, float to_mm) {
    float distance_mm = to_mm - from_mm;
    Motor_Direction_t dir;

    if (fabsf(distance_mm) < 0.0001f) {
        return 0U;
    }

    /* 估时前先按同一距离套用按距选速策略，保证 ETA 与后续实跑的速度/加减速同口径；
     * 若估完未实际发运动，下一次估时/发运动会重新校正，无残留风险 */
    if (MotorIsXAxis((MotorAxis_t)axis) || MotorIsYAxis((MotorAxis_t)axis)) {
        Production_Motor_SelectMoveSpeedPolicy((MotorAxis_t)axis, fabsf(distance_mm));
        /* X/Y 两臂同轴类走同一估时链（Z 走底层估算） */
        return EstimateXyMoveTimeMs(axis, fabsf(distance_mm));
    }

    dir = (distance_mm >= 0.0f) ? MOTOR_DIR_CW : MOTOR_DIR_CCW;
    if (MotorIsYAxis((MotorAxis_t)axis)) {
        dir = (dir == MOTOR_DIR_CW) ? MOTOR_DIR_CCW : MOTOR_DIR_CW;
    }
    return Axis_EstimateMoveTimeMs(axis, fabsf(distance_mm), dir);
}
