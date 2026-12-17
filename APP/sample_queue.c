/**
  ******************************************************************************
  * @file           : sample_queue.c
  * @brief          : 样品队列管理模块实现
  ******************************************************************************
  * @attention
  *
  * 本模块实现样品数据的FIFO队列管理：
  * - 最大支持24个样品
  * - 按到达顺序入账，真正挑选处理目标时再按实时Y筛选
  * - 维护队列账本，不替代状态机里的 current_sample 运行态镜像
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "sample_queue.h"
#include "intercept_calculator.h"
#include <string.h>
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化样品队列
  */
void SampleQueue_Init(SampleQueue_t* queue) {
    if (queue == NULL) {
        return;
    }
    queue->head = 0;
    queue->tail = 0;
    queue->count = 0;
    memset(queue->items, 0, sizeof(queue->items));
}

/**
  * @brief  样品入队
  * @note   队列按“到达顺序”入账，不在这里做按Y排序；
  *         真正挑下一颗样品时再用 FindNextSample() 按实时Y筛选。
  */
uint8_t SampleQueue_Push(SampleQueue_t* queue, const SampleData_t* sample) {
    if (queue == NULL || sample == NULL) {
        return 1;
    }

    taskENTER_CRITICAL();

    if (queue->count >= SAMPLE_QUEUE_SIZE) {
        taskEXIT_CRITICAL();
        return 1;  /* 队列已满 */
    }

    /* 复制样品数据到队尾 */
    memcpy(&queue->items[queue->tail], sample, sizeof(SampleData_t));

    /* 更新队尾索引（循环） */
    queue->tail = (queue->tail + 1) % SAMPLE_QUEUE_SIZE;
    queue->count++;

    taskEXIT_CRITICAL();
    return 0;
}

/**
  * @brief  样品出队
  * @note   仅提供基础队首弹出能力；主状态机现在更常用 RemoveAt/FindByIdentifier，
  *         因为当前处理样品未必永远就在逻辑队首。
  */
uint8_t SampleQueue_Pop(SampleQueue_t* queue, SampleData_t* sample) {
    if (queue == NULL) {
        return 1;
    }

    taskENTER_CRITICAL();

    if (queue->count == 0) {
        taskEXIT_CRITICAL();
        return 1;  /* 队列为空 */
    }

    /* 复制队首样品数据 */
    if (sample != NULL) {
        memcpy(sample, &queue->items[queue->head], sizeof(SampleData_t));
    }

    /* 更新队首索引（循环） */
    queue->head = (queue->head + 1) % SAMPLE_QUEUE_SIZE;
    queue->count--;

    taskEXIT_CRITICAL();
    return 0;
}

/**
  * @brief  查看队首样品（不出队）
  */
uint8_t SampleQueue_Peek(const SampleQueue_t* queue, SampleData_t* sample) {
    if (queue == NULL || sample == NULL) {
        return 1;
    }

    taskENTER_CRITICAL();

    if (queue->count == 0) {
        taskEXIT_CRITICAL();
        return 1;  /* 队列为空 */
    }

    memcpy(sample, &queue->items[queue->head], sizeof(SampleData_t));

    taskEXIT_CRITICAL();
    return 0;
}

/**
  * @brief  查看指定索引的样品（不出队）
  * @note   index 是逻辑索引（相对 head 的偏移），不是 items[] 的物理下标。
  */
uint8_t SampleQueue_PeekAt(const SampleQueue_t* queue, uint8_t index, SampleData_t* sample) {
    if (queue == NULL || sample == NULL) {
        return 1;
    }

    taskENTER_CRITICAL();

    if (index >= queue->count) {
        taskEXIT_CRITICAL();
        return 1;  /* 索引无效 */
    }

    /* 计算实际数组索引 */
    uint8_t actual_index = (queue->head + index) % SAMPLE_QUEUE_SIZE;
    memcpy(sample, &queue->items[actual_index], sizeof(SampleData_t));

    taskEXIT_CRITICAL();
    return 0;
}

/**
  * @brief  检查队列是否为空
  */
uint8_t SampleQueue_IsEmpty(const SampleQueue_t* queue) {
    if (queue == NULL) {
        return 1;
    }
    uint8_t result;
    taskENTER_CRITICAL();
    result = (queue->count == 0) ? 1 : 0;
    taskEXIT_CRITICAL();
    return result;
}

/**
  * @brief  检查队列是否已满
  */
uint8_t SampleQueue_IsFull(const SampleQueue_t* queue) {
    if (queue == NULL) {
        return 1;
    }
    uint8_t result;
    taskENTER_CRITICAL();
    result = (queue->count >= SAMPLE_QUEUE_SIZE) ? 1 : 0;
    taskEXIT_CRITICAL();
    return result;
}

/**
  * @brief  获取队列中样品数量
  */
uint8_t SampleQueue_GetCount(const SampleQueue_t* queue) {
    if (queue == NULL) {
        return 0;
    }
    uint8_t count;
    taskENTER_CRITICAL();
    count = queue->count;
    taskEXIT_CRITICAL();
    return count;
}

/**
  * @brief  清空队列
  */
void SampleQueue_Clear(SampleQueue_t* queue) {
    if (queue == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    queue->head = 0;
    queue->tail = 0;
    queue->count = 0;
    taskEXIT_CRITICAL();
}

/**
  * @brief  移除指定索引的样品
  * @note   index 是逻辑索引（相对 head 的偏移），不是 items[] 的真实下标。
  */
uint8_t SampleQueue_RemoveAt(SampleQueue_t* queue, uint8_t index) {
    if (queue == NULL) {
        return 1;
    }

    taskENTER_CRITICAL();

    if (index >= queue->count) {
        taskEXIT_CRITICAL();
        return 1;  /* 索引无效 */
    }

    /* 如果是队首，直接操作队列结构（不调用Pop避免嵌套锁） */
    if (index == 0) {
        queue->head = (queue->head + 1) % SAMPLE_QUEUE_SIZE;
        queue->count--;
        taskEXIT_CRITICAL();
        return 0;
    }

    /* 环形队列里删除中间元素的做法比较土，但够稳：
     * 直接把后续逻辑元素整体前移，保证逻辑顺序连续。 */
    for (uint8_t i = index; i < queue->count - 1; i++) {
        uint8_t curr_idx = (queue->head + i) % SAMPLE_QUEUE_SIZE;
        uint8_t next_idx = (queue->head + i + 1) % SAMPLE_QUEUE_SIZE;
        memcpy(&queue->items[curr_idx], &queue->items[next_idx], sizeof(SampleData_t));
    }

    /* 更新队尾索引 */
    queue->tail = (queue->tail + SAMPLE_QUEUE_SIZE - 1) % SAMPLE_QUEUE_SIZE;
    queue->count--;

    taskEXIT_CRITICAL();
    return 0;
}

/**
  * @brief  更新指定索引样品的状态
  * @note   这里只改队列账本标记，不附带任何位置推进或流程副作用。
  *         这样状态切换时职责单一，出了问题也更容易查是谁把样品改成那个状态的。
  */
uint8_t SampleQueue_UpdateStatus(SampleQueue_t* queue, uint8_t index, uint8_t status) {
    if (queue == NULL) {
        return 1;
    }

    taskENTER_CRITICAL();

    if (index >= queue->count) {
        taskEXIT_CRITICAL();
        return 1;  /* 索引无效 */
    }

    /* 计算实际数组索引 */
    uint8_t actual_index = (queue->head + index) % SAMPLE_QUEUE_SIZE;
    queue->items[actual_index].status = status;

    taskEXIT_CRITICAL();
    return 0;
}

/**
  * @brief  更新指定索引样品的实时位置
  * @note   这是直接覆写账本快照，不做传送带推演。
  *         适合上层已经算好 current_y/last_update_tick 的场景，
  *         比如异常恢复后把 current_sample 写回队列。
  */
uint8_t SampleQueue_UpdateRealtimePosition(
    SampleQueue_t* queue,
    uint8_t index,
    float current_y_mm,
    uint32_t last_update_tick_ms
) {
    if (queue == NULL) {
        return 1;
    }

    taskENTER_CRITICAL();

    if (index >= queue->count) {
        taskEXIT_CRITICAL();
        return 1;
    }

    {
        uint8_t actual_index = (queue->head + index) % SAMPLE_QUEUE_SIZE;
        queue->items[actual_index].current_y_mm = current_y_mm;
        queue->items[actual_index].last_update_tick_ms = last_update_tick_ms;
    }

    taskEXIT_CRITICAL();
    return 0;
}

/**
  * @brief  将队列中所有待处理样品推进到当前时刻
  * @note   这里只推进 PENDING 样品；正在处理的 current_sample 由状态机单独推进，
  *         避免队列账本和运行态镜像在同一轮里被双重推进。
  */
void SampleQueue_AdvancePendingToNow(
    SampleQueue_t* queue,
    float conveyor_speed,
    uint32_t current_time_ms
) {
    if (queue == NULL) {
        return;
    }

    taskENTER_CRITICAL();

    for (uint8_t i = 0; i < queue->count; i++) {
        uint8_t actual_index = (queue->head + i) % SAMPLE_QUEUE_SIZE;
        SampleData_t* sample = &queue->items[actual_index];

        if (sample->status != SAMPLE_STATUS_PENDING) {
            continue;
        }

        Intercept_AdvanceSampleToTime(sample, conveyor_speed, current_time_ms);
    }

    taskEXIT_CRITICAL();
}

/**
  * @brief  查找最下游（Y最大、最接近出口）的可处理样品索引
  * @note   使用快照策略缩小临界区范围
  * @note   设计上先在临界区内做队列快照，再到无锁区做浮点筛选，
  *         避免长时间拿着临界区跑浮点计算，把中断和别的任务憋死。
  * @retval 返回逻辑索引（相对 head 的偏移），不是 items[] 真实下标。
  */
uint8_t SampleQueue_FindNextSample(
    const SampleQueue_t* queue,
    float conveyor_speed,
    uint32_t current_time_ms
) {
    (void)conveyor_speed;
    (void)current_time_ms;

    if (queue == NULL) {
        return 0xFF;
    }

    /* ========== 阶段1：快照读取（加锁） ========== */
    uint8_t snapshot_count;
    SampleData_t snapshot[SAMPLE_QUEUE_SIZE];

    taskENTER_CRITICAL();
    snapshot_count = queue->count;
    if (snapshot_count == 0) {
        taskEXIT_CRITICAL();
        return 0xFF;
    }
    /* 快照队列数据 */
    for (uint8_t i = 0; i < snapshot_count; i++) {
        uint8_t actual_index = (queue->head + i) % SAMPLE_QUEUE_SIZE;
        memcpy(&snapshot[i], &queue->items[actual_index], sizeof(SampleData_t));
    }
    taskEXIT_CRITICAL();

    /* ========== 阶段2：浮点计算（无锁，基于快照） ==========
     * 这里用 current_y_mm 直接筛，不再重新按时间推导，
     * 前提是外层状态机每轮已先调用 AdvancePendingToNow() 做过统一推进。 */
    uint8_t best_index = 0xFF;
    /* 选样口径：最接近出口（Y最大）的最优先（流向 Y-→Y+，判定收口在 intercept_calculator）
     * 初始基准取极小哨兵值：区外样品（Y为负）也能参与比较，
     * 保证“未进分拣区即可选中、机械手提前到拦截点等待”的预置位策略真正生效。
     * 注意：不能用 SORTING_AREA_Y_MIN-1，入口边界为0时基准=-1，
     * 会把 Y<-1 的区外样品全部挡在选样之外 */
    float best_y = -1.0e9f;

    for (uint8_t i = 0; i < snapshot_count; i++) {
        /* 只处理待处理状态的样品 */
        if (snapshot[i].status != SAMPLE_STATUS_PENDING) {
            continue;
        }

        /* 读取当前Y坐标（外层已提前推进到当前时刻） */
        float current_y = snapshot[i].current_y_mm;

        /* 未进入分拣区（y<0）的样品也可选中：让机械手提前开到拦截点等待，
           不再等样品进区后才起步（预置位等待策略） */

        /* 检查是否已离开分拣区域（y > Y_MAX，出口） */
        if (Intercept_ShouldDiscard(current_y)) {
            continue;  /* 已离开分拣区域 */
        }

        /* 找Y坐标最大的（最接近出口，最先需要处理） */
        if (current_y > best_y) {
            best_y = current_y;
            best_index = i;
        }
    }

    return best_index;
}

/**
  * @brief  按 Y 从大到小列出全部可处理（PENDING 且未出区）候选的逻辑索引
  * @note   2026-11-12 P4 准入调度新增。只做取数与排序，**不知情跨臂判据**。
  *         过滤口径与 SampleQueue_FindNextSample 一致：只认 SAMPLE_STATUS_PENDING、
  *         跳过已出区料（y > SORTING_AREA_Y_MAX）。
  * @note   与 FindNextSample 的差别仅在「返回全部候选且按 Y 降序」，
  *         供上层逐个过可行性判据（准入门禁），命中第一个即可起步。
  * @note   排序键用 current_y_mm（外层每轮已先调 AdvancePendingToNow 推进到当前时刻）。
  *         Y 大 = 靠近出口 = 剩余时间少 → 优先尝试。
  */
uint8_t SampleQueue_GetPendingByYDesc(
    const SampleQueue_t* queue,
    uint8_t* out_idx,
    uint8_t max_cnt
) {
    if (queue == NULL || out_idx == NULL || max_cnt == 0U) {
        return 0U;
    }

    /* ========== 阶段1：快照读取（加锁） ========== */
    uint8_t snapshot_count;
    SampleData_t snapshot[SAMPLE_QUEUE_SIZE];

    taskENTER_CRITICAL();
    snapshot_count = queue->count;
    if (snapshot_count == 0U) {
        taskEXIT_CRITICAL();
        return 0U;
    }
    for (uint8_t i = 0; i < snapshot_count; i++) {
        uint8_t actual_index = (queue->head + i) % SAMPLE_QUEUE_SIZE;
        memcpy(&snapshot[i], &queue->items[actual_index], sizeof(SampleData_t));
    }
    taskEXIT_CRITICAL();

    /* ========== 阶段2：浮点筛选 + 插入排序（无锁，基于快照） ==========
     * 候选数最多 SAMPLE_QUEUE_SIZE(24)，插入排序 O(n^2) 完全够用，
     * 且避免引入 qsort 及其比较回调的额外依赖。
     * 排序键：current_y_mm 降序（Y 大 = 靠近出口 = 剩余时间少 = 优先尝试） */
    uint8_t cand_idx[SAMPLE_QUEUE_SIZE];
    float    cand_y[SAMPLE_QUEUE_SIZE];
    uint8_t cand_count = 0U;

    for (uint8_t i = 0; i < snapshot_count; i++) {
        if (snapshot[i].status != SAMPLE_STATUS_PENDING) {
            continue;
        }
        /* 已离开分拣区域的料不再作为候选（与 FindNextSample 同口径） */
        if (Intercept_ShouldDiscard(snapshot[i].current_y_mm)) {
            continue;
        }
        if (cand_count >= (uint8_t)SAMPLE_QUEUE_SIZE) {
            break;
        }
        cand_idx[cand_count] = i;              /* 逻辑索引 = 相对 head 的偏移 */
        cand_y[cand_count]  = snapshot[i].current_y_mm;
        cand_count++;
    }

    /* 插入排序：按 Y 降序 */
    for (uint8_t i = 1U; i < cand_count; i++) {
        uint8_t key_idx = cand_idx[i];
        float    key_y  = cand_y[i];
        uint8_t j = i;
        while (j > 0U && cand_y[j - 1U] < key_y) {
            cand_idx[j] = cand_idx[j - 1U];
            cand_y[j]  = cand_y[j - 1U];
            j--;
        }
        cand_idx[j] = key_idx;
        cand_y[j]  = key_y;
    }

    uint8_t out_count = (cand_count < max_cnt) ? cand_count : max_cnt;
    for (uint8_t i = 0; i < out_count; i++) {
        out_idx[i] = cand_idx[i];
    }

    return out_count;
}

/**
  * @brief  移除所有已离开分拣区域的样品
  * @note   使用快照+批量删除策略缩小临界区范围
  */
uint8_t SampleQueue_RemoveExpired(
    SampleQueue_t* queue,
    float conveyor_speed,
    uint32_t current_time_ms
) {
    return SampleQueue_RemoveExpiredDetailed(
        queue,
        conveyor_speed,
        current_time_ms,
        NULL,
        0
    );
}

/**
  * @brief  移除所有已离开分拣区域的样品，并可选保留被移除样品快照
  * @note   使用快照+批量删除策略缩小临界区范围
  * @note   removed_samples 的意义不是“完整历史日志”，只是给调用方一个本轮被删样品的快照，
  *         方便上层决定是否补发 reason=1 的失败通知。
  * @note   这里依赖外层先把队列统一推进到 current_time_ms，再按 current_y_mm 判定过期；
  *         本函数自己不再重复做时间推进，避免和 AdvancePendingToNow() 打架。
  */
uint8_t SampleQueue_RemoveExpiredDetailed(
    SampleQueue_t* queue,
    float conveyor_speed,
    uint32_t current_time_ms,
    SampleData_t* removed_samples,
    uint8_t max_removed
) {
    (void)conveyor_speed;
    (void)current_time_ms;

    if (queue == NULL) {
        return 0;
    }

    uint8_t to_remove[SAMPLE_QUEUE_SIZE];  /* 记录需要移除的索引 */
    uint8_t remove_count = 0;

    /* ========== 阶段1：快照读取（加锁） ========== */
    uint8_t snapshot_count;
    SampleData_t snapshot[SAMPLE_QUEUE_SIZE];

    taskENTER_CRITICAL();
    snapshot_count = queue->count;
    if (snapshot_count == 0) {
        taskEXIT_CRITICAL();
        return 0;
    }
    /* 快照队列数据 */
    for (uint8_t i = 0; i < snapshot_count; i++) {
        uint8_t actual_index = (queue->head + i) % SAMPLE_QUEUE_SIZE;
        memcpy(&snapshot[i], &queue->items[actual_index], sizeof(SampleData_t));
    }
    taskEXIT_CRITICAL();

    /* ========== 阶段2：浮点计算（无锁，基于快照） ========== */
    for (uint8_t i = 0; i < snapshot_count; i++) {
        float current_y = snapshot[i].current_y_mm;
        /* 流向 Y-→Y+：越过出口 Y_MAX 即为过期（判定收口在 intercept_calculator） */
        if (Intercept_ShouldDiscard(current_y)) {
            if (removed_samples != NULL && remove_count < max_removed) {
                memcpy(&removed_samples[remove_count], &snapshot[i], sizeof(SampleData_t));
            }
            to_remove[remove_count++] = i;  /* 记录逻辑索引 */
        }
    }

    /* ========== 阶段3：批量移除（加锁） ==========
     * 必须从后往前删，否则前面的删除会让后续逻辑索引整体左移，越删越乱。 */
    if (remove_count > 0) {
        taskENTER_CRITICAL();
        /* 从后往前移除，避免索引偏移问题 */
        for (int8_t i = remove_count - 1; i >= 0; i--) {
            uint8_t index = to_remove[i];
            /* 直接操作队列结构，不调用RemoveAt避免嵌套锁 */
            if (index == 0) {
                queue->head = (queue->head + 1) % SAMPLE_QUEUE_SIZE;
                queue->count--;
            } else if (index < queue->count) {
                /* 元素前移 */
                for (uint8_t j = index; j < queue->count - 1; j++) {
                    uint8_t curr_idx = (queue->head + j) % SAMPLE_QUEUE_SIZE;
                    uint8_t next_idx = (queue->head + j + 1) % SAMPLE_QUEUE_SIZE;
                    memcpy(&queue->items[curr_idx], &queue->items[next_idx], sizeof(SampleData_t));
                }
                queue->tail = (queue->tail + SAMPLE_QUEUE_SIZE - 1) % SAMPLE_QUEUE_SIZE;
                queue->count--;
            }
        }
        taskEXIT_CRITICAL();
    }

    return remove_count;
}

/**
  * @brief  根据时间戳和序列号查找样品在队列中的索引
  * @param  queue: 队列指针
  * @param  timestamp_ms: 样品时间戳
  * @param  sequence_number: 样品序列号
  * @retval 样品索引（逻辑索引），0xFF=未找到
  * @note   timestamp + sequence_number 是当前项目里找回样品实体的唯一可靠组合键。
  */
uint8_t SampleQueue_FindByIdentifier(
    const SampleQueue_t* queue,
    uint32_t timestamp_ms,
    uint16_t sequence_number
) {
    if (queue == NULL) {
        return 0xFF;
    }

    taskENTER_CRITICAL();

    uint8_t count = queue->count;
    for (uint8_t i = 0; i < count; i++) {
        uint8_t actual_index = (queue->head + i) % SAMPLE_QUEUE_SIZE;
        const SampleData_t* sample = &queue->items[actual_index];

        /* 双重匹配：时间戳 + 序列号 */
        if (sample->timestamp_ms == timestamp_ms &&
            sample->sequence_number == sequence_number) {
            taskEXIT_CRITICAL();
            return i;  /* 返回逻辑索引 */
        }
    }

    taskEXIT_CRITICAL();
    return 0xFF;  /* 未找到 */
}
