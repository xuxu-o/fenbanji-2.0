/**
  ******************************************************************************
  * @file           : intercept_calculator.h
  * @brief          : 拦截点计算模块头文件
  ******************************************************************************
  * @attention
  *
  * 本模块实现样品拦截点的计算：
  * - 样品位置追踪（时间补偿算法）
  * - 最优拦截点计算
  * - 可达性判断
  *
  * 坐标系说明：
  * - 样品从Y-向Y+移动（传送带方向）
  * - 样品初始Y坐标 = -(camera_offset)（样品在分拣区入口前被相机检测到）
  * - 样品进入分拣区域：Y >= SORTING_AREA_Y_MIN (0)
  * - 样品离开分拣区域：Y > SORTING_AREA_Y_MAX (400)
  *
  ******************************************************************************
  */
/* 拦截计算模块只负责“时间和几何上的可达性判断”，不直接驱动电机。
 * 你可以把它理解成状态机的规划器：
 * - 输入：样品当前位置、机械手当前位置、皮带速度、Z下压前置时间
 * - 输出：一个是否可达、何时到位、在哪拦截的 InterceptPlan_t */

#ifndef __INTERCEPT_CALCULATOR_H__
#define __INTERCEPT_CALCULATOR_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "production_types.h"

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief  初始化拦截计算器
  * @retval 无
  */
void Intercept_Init(void);

/**
  * @brief  设置摄像头偏移量
  * @param  offset_mm: 摄像头到分拣区域入口的距离 (mm)
  * @retval 无
  */
void Intercept_SetCameraOffset(float offset_mm);

/**
  * @brief  获取摄像头偏移量
  * @retval 摄像头偏移量 (mm)
  */
float Intercept_GetCameraOffset(void);

/**
  * @brief  设置传送带速度
  * @param  speed: 传送带速度 (mm/s)
  * @retval 无
  */
void Intercept_SetConveyorSpeed(float speed);

/**
  * @brief  获取传送带速度
  * @retval 传送带速度 (mm/s)
  */
float Intercept_GetConveyorSpeed(void);

/**
  * @brief  设置机械手X轴速度
  * @param  speed: 机械手X轴速度 (mm/s)
  * @note   兼容旧接口保留；当前XY估时已改为复用底层电机参数，此接口不再直接参与拦截时间计算
  * @retval 无
  */
void Intercept_SetGripperSpeedX(float speed);

/**
  * @brief  设置机械手Y轴速度
  * @param  speed: 机械手Y轴速度 (mm/s)
  * @note   兼容旧接口保留；当前XY估时已改为复用底层电机参数，此接口不再直接参与拦截时间计算
  * @retval 无
  */
void Intercept_SetGripperSpeedY(float speed);

/**
  * @brief  设置机械手XY轴速度
  * @param  speed: 机械手XY轴速度 (mm/s)
  * @note   兼容旧接口保留；当前XY估时已改为复用底层电机参数，此接口不再直接参与拦截时间计算
  * @retval 无
  */
void Intercept_SetGripperSpeedXY(float speed);

/**
  * @brief  设置机械手Z轴速度
  * @param  speed: 机械手Z轴速度 (mm/s)
  * @retval 无
  */
void Intercept_SetGripperSpeedZ(float speed);

/**
  * @brief  设置Z轴下降时间
  * @param  time_ms: Z轴从启动下降到到达吸附高度的时间 (ms)
  * @retval 无
  */
void Intercept_SetZDescentTimeMs(uint16_t time_ms);

/**
  * @brief  获取Z轴下降时间
  * @retval Z轴从启动下降到到达吸附高度的时间 (ms)
  */
uint16_t Intercept_GetZDescentTimeMs(void);

/**
  * @brief  将样品位置按指定传送带速度推进到目标时刻
  * @param  sample: 样品数据指针
  * @param  conveyor_speed: 传送带速度 (mm/s)
  * @param  current_time_ms: 当前时间戳 (ms)
  * @retval 无
  * @note   这是“就地改写样品账本”的接口，调用后 sample->current_y_mm 会被更新。
  */
void Intercept_AdvanceSampleToTime(
    SampleData_t* sample,
    float conveyor_speed,
    uint32_t current_time_ms
);

/**
  * @brief  计算样品当前Y坐标
  * @param  sample: 样品数据指针
  * @param  current_time_ms: 当前时间戳 (ms)
  * @retval 样品当前Y坐标 (mm)
  */
float Intercept_GetSampleCurrentY(const SampleData_t* sample, uint32_t current_time_ms);

/**
  * @brief  检查样品是否已进入分拣区域
  * @param  current_y: 样品当前Y坐标
  * @retval 1=已进入（Y >= SORTING_AREA_Y_MIN），0=未进入
  */
uint8_t Intercept_IsInSortingArea(float current_y);

/**
  * @brief  检查样品是否已离开分拣区域（应舍弃）
  * @param  current_y: 样品当前Y坐标
  * @retval 1=已离开（Y > SORTING_AREA_Y_MAX），0=仍在区域内
  */
uint8_t Intercept_ShouldDiscard(float current_y);

/**
  * @brief  计算最优拦截点
  * @param  sample: 样品数据指针
  * @param  current_time_ms: 当前时间戳 (ms)
  * @param  gripper_x: 机械手当前X坐标 (mm)
  * @param  gripper_y: 机械手当前Y坐标 (mm)
  * @param  plan: 输出拦截计划指针
  * @retval 0=计算成功, 1=样品未进入分拣区域, 2=样品已离开, 3=不可达
  * @note   成功并不代表立刻下压，只表示“若马上朝 plan->intercept_x/y 赶，
  *         机械手能在样品到达该点前把 XY 和 Z 前置时间都准备好”。
  */
uint8_t Intercept_Calculate(
    const SampleData_t* sample,
    uint32_t current_time_ms,
    float gripper_x,
    float gripper_y,
    InterceptPlan_t* plan
);

/**
  * @brief  计算机械手到达指定位置所需时间
  * @param  from_x: 起始X坐标 (mm)
  * @param  from_y: 起始Y坐标 (mm)
  * @param  to_x: 目标X坐标 (mm)
  * @param  to_y: 目标Y坐标 (mm)
  * @retval 所需时间 (ms)
  */
uint32_t Intercept_CalculateMoveTime(float from_x, float from_y, float to_x, float to_y);

/**
  * @brief  计算样品到达指定Y坐标所需时间
  * @param  sample: 样品数据指针
  * @param  current_time_ms: 当前时间戳 (ms)
  * @param  target_y: 目标Y坐标 (mm)
  * @retval 所需时间 (ms)，如果样品已过目标位置返回0
  */
uint32_t Intercept_CalculateSampleArrivalTime(
    const SampleData_t* sample,
    uint32_t current_time_ms,
    float target_y
);

/**
  * @brief  创建样品数据（设置初始Y坐标）
  * @param  sample: 样品数据指针（输出）
  * @param  zone_id: 目标区域ID
  * @param  camera_x: 摄像头位置X坐标 (float)
  * @param  timestamp_ms: 接收时间戳
  * @retval 无
  * @note   新样品一入账就会拿到 sequence_number，后续状态机主要靠它配合 timestamp 找回该样品。
  */
/**
  * @brief  创建样品数据
  * @param  sample: 样品数据指针（输出）
  * @param  zone_id: 物料种类ID
  * @param  camera_x: 摄像头位置X坐标 (mm)
  * @param  length_x: 物料X方向尺寸 (mm)
  * @param  width_y: 物料Y方向尺寸 (mm)
  * @param  timestamp_ms: 时间戳 (ms)
  * @retval 无
  */
void Intercept_CreateSampleData(
    SampleData_t* sample,
    uint8_t zone_id,
    float camera_x,
    float length_x,
    float width_y,
    uint32_t timestamp_ms
);

#ifdef __cplusplus
}
#endif

#endif /* __INTERCEPT_CALCULATOR_H__ */
