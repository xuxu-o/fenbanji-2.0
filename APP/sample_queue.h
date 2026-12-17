/**
  ******************************************************************************
  * @file           : sample_queue.h
  * @brief          : 样品队列管理模块头文件
  ******************************************************************************
  * @attention
  *
  * 本模块实现样品数据的FIFO队列管理：
  * - 最大支持24个样品
  * - 按Y坐标排序（Y坐标小的优先处理）
  * - 支持时间戳更新和位置计算
  *
  ******************************************************************************
  */
/* 队列模块在本项目里的定位不是“纯 FIFO 容器”，而是“待处理样品账本”：
 * - 保存摄像头刚识别到的样品快照
 * - 记录样品随传送带推进后的实时 Y 坐标
 * - 支持按 timestamp + sequence_number 找回当前处理的那一颗
 * - 允许状态机在 TRACK/ESTOP/超时/完成路径里对同一条样品记录做回写 */

#ifndef __SAMPLE_QUEUE_H__
#define __SAMPLE_QUEUE_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "production_types.h"

/* Exported functions prototypes ---------------------------------------------*/

/**
  * @brief  初始化样品队列
  * @param  queue: 队列指针
  * @retval 无
  */
void SampleQueue_Init(SampleQueue_t* queue);

/**
  * @brief  样品入队
  * @param  queue: 队列指针
  * @param  sample: 样品数据指针
  * @retval 0=成功, 1=队列已满
  */
uint8_t SampleQueue_Push(SampleQueue_t* queue, const SampleData_t* sample);

/**
  * @brief  样品出队
  * @param  queue: 队列指针
  * @param  sample: 输出样品数据指针
  * @retval 0=成功, 1=队列为空
  */
uint8_t SampleQueue_Pop(SampleQueue_t* queue, SampleData_t* sample);

/**
  * @brief  查看队首样品（不出队）
  * @param  queue: 队列指针
  * @param  sample: 输出样品数据指针
  * @retval 0=成功, 1=队列为空
  */
uint8_t SampleQueue_Peek(const SampleQueue_t* queue, SampleData_t* sample);

/**
  * @brief  查看指定索引的样品（不出队）
  * @param  queue: 队列指针
  * @param  index: 索引（0=队首）
  * @param  sample: 输出样品数据指针
  * @retval 0=成功, 1=索引无效
  */
uint8_t SampleQueue_PeekAt(const SampleQueue_t* queue, uint8_t index, SampleData_t* sample);

/**
  * @brief  检查队列是否为空
  * @param  queue: 队列指针
  * @retval 1=空, 0=非空
  */
uint8_t SampleQueue_IsEmpty(const SampleQueue_t* queue);

/**
  * @brief  检查队列是否已满
  * @param  queue: 队列指针
  * @retval 1=满, 0=未满
  */
uint8_t SampleQueue_IsFull(const SampleQueue_t* queue);

/**
  * @brief  获取队列中样品数量
  * @param  queue: 队列指针
  * @retval 样品数量
  */
uint8_t SampleQueue_GetCount(const SampleQueue_t* queue);

/**
  * @brief  清空队列
  * @param  queue: 队列指针
  * @retval 无
  */
void SampleQueue_Clear(SampleQueue_t* queue);

/**
  * @brief  移除指定索引的样品
  * @param  queue: 队列指针
  * @param  index: 索引（0=队首）
  * @retval 0=成功, 1=索引无效
  */
uint8_t SampleQueue_RemoveAt(SampleQueue_t* queue, uint8_t index);

/**
  * @brief  更新指定索引样品的状态
  * @param  queue: 队列指针
  * @param  index: 索引（0=队首）
  * @param  status: 新状态
  * @retval 0=成功, 1=索引无效
  */
uint8_t SampleQueue_UpdateStatus(SampleQueue_t* queue, uint8_t index, uint8_t status);

/**
  * @brief  更新指定索引样品的实时位置
  * @param  queue: 队列指针
  * @param  index: 索引（0=队首）
  * @param  current_y_mm: 最新实时Y坐标
  * @param  last_update_tick_ms: 最新推进时间戳
  * @retval 0=成功, 1=索引无效
  */
uint8_t SampleQueue_UpdateRealtimePosition(
    SampleQueue_t* queue,
    uint8_t index,
    float current_y_mm,
    uint32_t last_update_tick_ms
);

/**
  * @brief  将队列中所有待处理样品推进到当前时刻
  * @param  queue: 队列指针
  * @param  conveyor_speed: 传送带速度 (mm/s)
  * @param  current_time_ms: 当前时间戳 (ms)
  * @retval 无
  */
void SampleQueue_AdvancePendingToNow(
    SampleQueue_t* queue,
    float conveyor_speed,
    uint32_t current_time_ms
);

/**
  * @brief  查找Y坐标最小的可处理样品索引
  * @param  queue: 队列指针
  * @param  conveyor_speed: 传送带速度 (mm/s)
  * @param  current_time_ms: 当前时间戳 (ms)
  * @retval 样品索引，0xFF=无可处理样品
  * @note   只返回已进入分拣区域且状态为PENDING的样品
  * @note   返回的是“逻辑索引”(0=当前队首)，不是底层环形数组真实下标
  */
uint8_t SampleQueue_FindNextSample(
    const SampleQueue_t* queue,
    float conveyor_speed,
    uint32_t current_time_ms
);

/**
  * @brief  按 Y 从大到小列出全部可处理（PENDING 且未出区）候选的逻辑索引
  * @param  queue: 队列指针
  * @param  out_idx: 输出缓冲区，填入逻辑索引（0=当前队首），按 Y 降序
  * @param  max_cnt: 输出缓冲区可容纳的条目数
  * @retval 实际写入的条目数（0=无可处理样品）
  * @note   2026-11-12 P4 准入调度新增：本函数**只做取数与排序，不知情跨臂判据**。
  *         过滤口径与 SampleQueue_FindNextSample 完全一致（只认 SAMPLE_STATUS_PENDING、
  *         跳过 Intercept_ShouldDiscard(y>SORTING_AREA_Y_MAX) 的已出区料）；
  *         差别仅在于「返回全部候选且按 Y 降序」，供上层逐个过可行性判据。
  * @note   返回的是**逻辑索引**（相对 head 的偏移），与 FindNextSample / PeekAt /
  *         UpdateStatus 口径一致，可直接喂给 PeekAt 取样品。
  * @note   复用 FindNextSample 的「快照 + 临界区」模式：阶段1 在临界区内 memcpy 快照，
  *         阶段2 无锁做浮点比较，不在临界区内做业务判断。
  */
uint8_t SampleQueue_GetPendingByYDesc(
    const SampleQueue_t* queue,
    uint8_t* out_idx,
    uint8_t max_cnt
);

/**
  * @brief  移除所有已离开分拣区域的样品
  * @param  queue: 队列指针
  * @param  conveyor_speed: 传送带速度 (mm/s)
  * @param  current_time_ms: 当前时间戳 (ms)
  * @retval 移除的样品数量
  */
uint8_t SampleQueue_RemoveExpired(
    SampleQueue_t* queue,
    float conveyor_speed,
    uint32_t current_time_ms
);

/**
  * @brief  移除所有已离开分拣区域的样品，并可选回传被移除样品快照
  * @param  queue: 队列指针
  * @param  conveyor_speed: 传送带速度 (mm/s)
  * @param  current_time_ms: 当前时间戳 (ms)
  * @param  removed_samples: 输出被移除样品快照的缓冲区（可为NULL）
  * @param  max_removed: removed_samples缓冲区容量
  * @retval 移除的样品数量
  */
uint8_t SampleQueue_RemoveExpiredDetailed(
    SampleQueue_t* queue,
    float conveyor_speed,
    uint32_t current_time_ms,
    SampleData_t* removed_samples,
    uint8_t max_removed
);

/**
  * @brief  根据时间戳和序列号查找样品在队列中的索引
  * @param  queue: 队列指针
  * @param  timestamp_ms: 样品时间戳
  * @param  sequence_number: 样品序列号
  * @retval 样品索引（逻辑索引），0xFF=未找到
  * @note   这是状态机找回“当前处理样品对应队列槽位”的主键接口，
  *         不依赖 zone_id，避免同一区域连续来样时误匹配。
  */
uint8_t SampleQueue_FindByIdentifier(
    const SampleQueue_t* queue,
    uint32_t timestamp_ms,
    uint16_t sequence_number
);

#ifdef __cplusplus
}
#endif

#endif /* __SAMPLE_QUEUE_H__ */
