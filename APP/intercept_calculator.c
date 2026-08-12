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
#define SAMPLE_PICKUP_X_OFFSET_MM   (-8.0f)

/* 视觉X → 机台X 换算：方向相反（取反）且视觉原点在机台X+侧 350mm 处。
 * 机台X = -视觉X + VISION_X_ORIGIN_OFFSET_MM */
#define VISION_X_ORIGIN_OFFSET_MM   350.0f

/* Private variables ---------------------------------------------------------*/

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
    /* 与实跑同口径：按同一距离先套用按距选速策略再估时 */
    Production_Motor_SelectMoveSpeedPolicy(MOTOR_AXIS_Z, PICKUP_FIXED_DESCENT_MM);
    return (uint16_t)Axis_EstimateMoveTimeMs(AXIS_Z, PICKUP_FIXED_DESCENT_MM, MOTOR_DIR_CW);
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
    uint32_t time_x = EstimateAxisMoveTimeMs(AXIS_X, from_x, to_x);
    uint32_t time_y = EstimateAxisMoveTimeMs(AXIS_Y, from_y, to_y);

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

    /* 只补偿下抓样品的实际拦截X，不改上位机原始坐标账本。 */
    float intercept_x = sample->camera_x + SAMPLE_PICKUP_X_OFFSET_MM;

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
    const uint32_t gripper_arrival_time_x = EstimateAxisMoveTimeMs(AXIS_X, gripper_x, intercept_x);

    /* 从样品当前位置一路往上游扫（Y+方向）：
     * 谁先满足"机械手来得及且等待最短"，就优先拿谁。
     * 这样做的好处是简单、稳，坏处是精度受 search_step 限制，但对当前设备够用了。 */
    for (float test_y = search_start_y; test_y <= planning_y_max; test_y += search_step) {
        /* 计算样品到达此Y坐标所需时间 */
        uint32_t sample_arrival_time = Intercept_CalculateSampleArrivalTime(sample, current_time_ms, test_y);

        /* 计算机械手到达此位置所需时间 */
        uint32_t gripper_arrival_time_y = EstimateAxisMoveTimeMs(AXIS_Y, gripper_y, test_y);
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
    float length_x,
    float width_y,
    uint32_t timestamp_ms
) {
    if (sample == NULL) {
        return;
    }

    sample->zone_id = zone_id;
    /* 视觉X换算到机台坐标系：方向相反取反，再加原点偏移 +350mm（发+5去-5+350） */
    sample->camera_x = -camera_x + VISION_X_ORIGIN_OFFSET_MM;
    sample->length_x = length_x;
    sample->width_y = width_y;
    /* 初始Y坐标 = -(摄像头偏移量)：样品从Y-侧进入，相机在分拣区入口前 403mm */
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
    if (axis == AXIS_X || axis == AXIS_Y) {
        Production_Motor_SelectMoveSpeedPolicy((MotorAxis_t)axis, fabsf(distance_mm));
    }

    dir = (distance_mm >= 0.0f) ? MOTOR_DIR_CW : MOTOR_DIR_CCW;
    return Axis_EstimateMoveTimeMs(axis, fabsf(distance_mm), dir);
}
