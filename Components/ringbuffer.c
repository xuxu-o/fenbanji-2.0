/**
 * @file    ringbuffer.c
 * @brief   环形缓冲区（Ring Buffer）实现
 * 
 * @details 本模块实现了一个高效的环形缓冲区，主要特性：
 *          - 采用镜像位（mirror bit）技术区分满/空状态
 *          - 支持单字节和批量数据的读写操作
 *          - 支持强制写入（覆盖旧数据）模式
 *          - 无需浪费一个字节的存储空间
 * 
 * @copyright Copyright (c) 2006-2021, RT-Thread Development Team
 *            SPDX-License-Identifier: Apache-2.0
 * 
 * @note    Change Logs:
 *          2012-09-30  Bernard     first version.
 *          2013-05-08  Grissiom    reimplement
 *          2016-08-18  heyuanjie   add interface
 *          2021-07-20  arminker    fix write_index bug in rt_ringbuffer_put_force
 *          2021-08-14  Jackistang  add comments for function interface.
 */

#include "ringbuffer.h"
#include <string.h>

/*============================================================================*/
/*                              内部函数                                       */
/*============================================================================*/

/**
 * @brief   获取环形缓冲区的状态
 * 
 * @param   rb      环形缓冲区控制块指针
 * 
 * @return  RT_RINGBUFFER_EMPTY:    缓冲区为空
 *          RT_RINGBUFFER_FULL:     缓冲区已满
 *          RT_RINGBUFFER_HALFFULL: 缓冲区半满
 * 
 * @details 状态判断逻辑：
 *          - 读写索引相同且镜像位相同 -> 空
 *          - 读写索引相同但镜像位不同 -> 满
 *          - 其他情况 -> 半满
 */
enum rt_ringbuffer_state rt_ringbuffer_status(struct rt_ringbuffer *rb)
{
    if (rb->read_index == rb->write_index)
    {
        /* 读写索引相同，需要通过镜像位判断是空还是满 */
        if (rb->read_mirror == rb->write_mirror)
            return RT_RINGBUFFER_EMPTY;  /* 镜像位相同，缓冲区为空 */
        else
            return RT_RINGBUFFER_FULL;   /* 镜像位不同，缓冲区已满 */
    }
    return RT_RINGBUFFER_HALFFULL;       /* 读写索引不同，缓冲区半满 */
}

/*============================================================================*/
/*                              初始化与重置                                   */
/*============================================================================*/

/**
 * @brief   初始化环形缓冲区对象
 *
 * @param   rb      环形缓冲区控制块指针
 * @param   pool    缓冲区内存池指针（由调用者分配）
 * @param   size    缓冲区大小（字节）
 * 
 * @note    size会被向下对齐到4字节边界
 */
void rt_ringbuffer_init(struct rt_ringbuffer *rb,
                        rt_uint8_t           *pool,
                        rt_int16_t            size)
{
    RT_ASSERT(rb != NULL);
    RT_ASSERT(size > 0);

    /* 初始化读写索引和镜像位为0 */
    rb->read_mirror = rb->read_index = 0;
    rb->write_mirror = rb->write_index = 0;

    /* 设置缓冲区指针和大小（向下对齐到4字节边界） */
    rb->buffer_ptr = pool;
    rb->buffer_size = RT_ALIGN_DOWN(size, 4);
}

/**
 * @brief   重置环形缓冲区，清空所有数据
 *
 * @param   rb      环形缓冲区控制块指针
 */
void rt_ringbuffer_reset(struct rt_ringbuffer *rb)
{
    RT_ASSERT(rb != RT_NULL);

    /* 将所有索引和镜像位归零 */
    rb->read_mirror = 0;
    rb->read_index = 0;
    rb->write_mirror = 0;
    rb->write_index = 0;
}

/*============================================================================*/
/*                              数据写入函数                                   */
/*============================================================================*/

/**
 * @brief   向环形缓冲区写入数据块（空间不足时丢弃超出部分）
 *
 * @param   rb      环形缓冲区控制块指针
 * @param   ptr     待写入数据的指针
 * @param   length  待写入数据的长度（字节）
 *
 * @return  实际写入的字节数
 * 
 * @note    如果缓冲区剩余空间不足，只写入能容纳的部分
 */
rt_size_t rt_ringbuffer_put(struct rt_ringbuffer *rb,
                            const rt_uint8_t     *ptr,
                            rt_uint16_t           length)
{
    rt_uint16_t size;

    RT_ASSERT(rb != RT_NULL);

    /* 获取缓冲区剩余空间 */
    size = rt_ringbuffer_space_len(rb);

    /* 没有剩余空间，直接返回 */
    if (size == 0)
        return 0;

    /* 空间不足时，只写入能容纳的部分 */
    if (size < length)
        length = size;

    /* 
     * 判断是否需要分两段写入（环形缓冲区回绕）
     * 如果从write_index到缓冲区末尾的空间足够，一次写入即可
     */
    if (rb->buffer_size - rb->write_index > length)
    {
        /* 情况1：不需要回绕，直接拷贝 */
        rt_memcpy(&rb->buffer_ptr[rb->write_index], ptr, length);
        rb->write_index += length;
        return length;
    }

    /* 
     * 情况2：需要回绕，分两段写入
     * 第一段：从write_index写到缓冲区末尾
     * 第二段：从缓冲区开头写入剩余数据
     */
    rt_memcpy(&rb->buffer_ptr[rb->write_index],
              &ptr[0],
              rb->buffer_size - rb->write_index);
    rt_memcpy(&rb->buffer_ptr[0],
              &ptr[rb->buffer_size - rb->write_index],
              length - (rb->buffer_size - rb->write_index));

    /* 写指针回绕到缓冲区开头，翻转镜像位 */
    rb->write_mirror = ~rb->write_mirror;
    rb->write_index = length - (rb->buffer_size - rb->write_index);

    return length;
}

/**
 * @brief   强制向环形缓冲区写入数据块（空间不足时覆盖旧数据）
 *
 * @param   rb      环形缓冲区控制块指针
 * @param   ptr     待写入数据的指针
 * @param   length  待写入数据的长度（字节）
 *
 * @return  实际写入的字节数
 * 
 * @note    如果缓冲区空间不足，会覆盖最旧的数据
 */
rt_size_t rt_ringbuffer_put_force(struct rt_ringbuffer *rb,
                                  const rt_uint8_t     *ptr,
                                  rt_uint16_t           length)
{
    rt_uint16_t space_length;

    RT_ASSERT(rb != RT_NULL);

    /* 获取当前剩余空间 */
    space_length = rt_ringbuffer_space_len(rb);

    /* 
     * 如果写入长度超过缓冲区总大小，只保留最后buffer_size字节的数据
     * 这样可以保证最新的数据被保留
     */
    if (length > rb->buffer_size)
    {
        ptr = &ptr[length - rb->buffer_size];
        length = rb->buffer_size;
    }

    /* 判断是否需要分两段写入 */
    if (rb->buffer_size - rb->write_index > length)
    {
        /* 情况1：不需要回绕，直接拷贝 */
        rt_memcpy(&rb->buffer_ptr[rb->write_index], ptr, length);
        rb->write_index += length;

        /* 如果写入的数据量超过了剩余空间，需要移动读指针（覆盖旧数据） */
        if (length > space_length)
            rb->read_index = rb->write_index;

        return length;
    }

    /* 
     * 情况2：需要回绕，分两段写入
     */
    rt_memcpy(&rb->buffer_ptr[rb->write_index],
              &ptr[0],
              rb->buffer_size - rb->write_index);
    rt_memcpy(&rb->buffer_ptr[0],
              &ptr[rb->buffer_size - rb->write_index],
              length - (rb->buffer_size - rb->write_index));

    /* 写指针回绕，翻转镜像位 */
    rb->write_mirror = ~rb->write_mirror;
    rb->write_index = length - (rb->buffer_size - rb->write_index);

    /* 如果覆盖了旧数据，需要调整读指针 */
    if (length > space_length)
    {
        /* 如果写指针回绕后小于等于读指针，读指针也需要翻转镜像位 */
        if (rb->write_index <= rb->read_index)
            rb->read_mirror = ~rb->read_mirror;
        rb->read_index = rb->write_index;
    }

    return length;
}

/**
 * @brief   向环形缓冲区写入单个字节（空间不足时失败）
 *
 * @param   rb      环形缓冲区控制块指针
 * @param   ch      待写入的字节
 *
 * @return  1: 写入成功
 *          0: 缓冲区已满，写入失败
 */
rt_size_t rt_ringbuffer_putchar(struct rt_ringbuffer *rb, const rt_uint8_t ch)
{
    RT_ASSERT(rb != RT_NULL);

    /* 检查是否有剩余空间 */
    if (!rt_ringbuffer_space_len(rb))
        return 0;

    /* 写入数据 */
    rb->buffer_ptr[rb->write_index] = ch;

    /* 更新写索引，如果到达缓冲区末尾则回绕 */
    if (rb->write_index == rb->buffer_size - 1)
    {
        /* 回绕到缓冲区开头，翻转镜像位 */
        rb->write_mirror = ~rb->write_mirror;
        rb->write_index = 0;
    }
    else
    {
        rb->write_index++;
    }

    return 1;
}

/**
 * @brief   强制向环形缓冲区写入单个字节（空间不足时覆盖旧数据）
 *
 * @param   rb      环形缓冲区控制块指针
 * @param   ch      待写入的字节
 *
 * @return  始终返回1
 */
rt_size_t rt_ringbuffer_putchar_force(struct rt_ringbuffer *rb, const rt_uint8_t ch)
{
    enum rt_ringbuffer_state old_state;

    RT_ASSERT(rb != RT_NULL);

    /* 记录写入前的状态，用于判断是否需要移动读指针 */
    old_state = rt_ringbuffer_status(rb);

    /* 写入数据 */
    rb->buffer_ptr[rb->write_index] = ch;

    /* 更新写索引 */
    if (rb->write_index == rb->buffer_size - 1)
    {
        /* 写指针回绕 */
        rb->write_mirror = ~rb->write_mirror;
        rb->write_index = 0;
        
        /* 如果之前是满的，读指针也需要跟着移动（覆盖旧数据） */
        if (old_state == RT_RINGBUFFER_FULL)
        {
            rb->read_mirror = ~rb->read_mirror;
            rb->read_index = rb->write_index;
        }
    }
    else
    {
        rb->write_index++;
        
        /* 如果之前是满的，读指针跟着移动 */
        if (old_state == RT_RINGBUFFER_FULL)
            rb->read_index = rb->write_index;
    }

    return 1;
}

/*============================================================================*/
/*                              数据读取函数                                   */
/*============================================================================*/

/**
 * @brief   从环形缓冲区读取数据块
 *
 * @param   rb      环形缓冲区控制块指针
 * @param   ptr     用于存放读取数据的缓冲区指针
 * @param   length  期望读取的字节数
 *
 * @return  实际读取的字节数
 */
rt_size_t rt_ringbuffer_get(struct rt_ringbuffer *rb,
                            rt_uint8_t           *ptr,
                            rt_uint16_t           length)
{
    rt_size_t size;

    RT_ASSERT(rb != RT_NULL);

    /* 获取缓冲区中的数据量 */
    size = rt_ringbuffer_data_len(rb);

    /* 缓冲区为空 */
    if (size == 0)
        return 0;

    /* 数据量不足时，只读取实际存在的数据 */
    if (size < length)
        length = size;

    /* 判断是否需要分两段读取 */
    if (rb->buffer_size - rb->read_index > length)
    {
        /* 情况1：不需要回绕，直接拷贝 */
        rt_memcpy(ptr, &rb->buffer_ptr[rb->read_index], length);
        rb->read_index += length;
        return length;
    }

    /* 
     * 情况2：需要回绕，分两段读取
     * 第一段：从read_index读到缓冲区末尾
     * 第二段：从缓冲区开头读取剩余数据
     */
    rt_memcpy(&ptr[0],
              &rb->buffer_ptr[rb->read_index],
              rb->buffer_size - rb->read_index);
    rt_memcpy(&ptr[rb->buffer_size - rb->read_index],
              &rb->buffer_ptr[0],
              length - (rb->buffer_size - rb->read_index));

    /* 读指针回绕，翻转镜像位 */
    rb->read_mirror = ~rb->read_mirror;
    rb->read_index = length - (rb->buffer_size - rb->read_index);

    return length;
}

/**
 * @brief   查看环形缓冲区中的数据（获取指向第一个可读字节的指针）
 *
 * @param   rb      环形缓冲区控制块指针
 * @param   ptr     输出参数，返回指向第一个可读字节的指针
 *
 * @return  从当前读位置到缓冲区末尾的连续可读字节数
 * 
 * @warning 建议只读取一个字节，否则可能导致问题
 * @note    此函数会更新读索引，实际上会消费数据
 */
rt_size_t rt_ringbuffer_peek(struct rt_ringbuffer *rb, rt_uint8_t **ptr)
{
    rt_size_t size;

    RT_ASSERT(rb != RT_NULL);

    *ptr = RT_NULL;

    /* 获取缓冲区中的数据量 */
    size = rt_ringbuffer_data_len(rb);

    /* 缓冲区为空 */
    if (size == 0)
        return 0;

    /* 返回指向第一个可读字节的指针 */
    *ptr = &rb->buffer_ptr[rb->read_index];

    /* 计算从read_index到缓冲区末尾的连续数据量 */
    if ((rt_size_t)(rb->buffer_size - rb->read_index) > size)
    {
        rb->read_index += size;
        return size;
    }

    /* 数据跨越缓冲区边界，只返回到末尾的部分 */
    size = rb->buffer_size - rb->read_index;

    /* 读指针回绕 */
    rb->read_mirror = ~rb->read_mirror;
    rb->read_index = 0;

    return size;
}

/**
 * @brief   从环形缓冲区读取单个字节
 *
 * @param   rb      环形缓冲区控制块指针
 * @param   ch      用于存放读取字节的指针
 *
 * @return  1: 读取成功
 *          0: 缓冲区为空
 */
rt_size_t rt_ringbuffer_getchar(struct rt_ringbuffer *rb, rt_uint8_t *ch)
{
    RT_ASSERT(rb != RT_NULL);

    /* 检查缓冲区是否为空 */
    if (!rt_ringbuffer_data_len(rb))
        return 0;

    /* 读取数据 */
    *ch = rb->buffer_ptr[rb->read_index];

    /* 更新读索引，如果到达缓冲区末尾则回绕 */
    if (rb->read_index == rb->buffer_size - 1)
    {
        /* 回绕到缓冲区开头，翻转镜像位 */
        rb->read_mirror = ~rb->read_mirror;
        rb->read_index = 0;
    }
    else
    {
        rb->read_index++;
    }

    return 1;
}

/*============================================================================*/
/*                              状态查询函数                                   */
/*============================================================================*/

/**
 * @brief   获取环形缓冲区中的数据长度
 *
 * @param   rb      环形缓冲区控制块指针
 *
 * @return  缓冲区中已存储的数据字节数
 */
rt_size_t rt_ringbuffer_data_len(struct rt_ringbuffer *rb)
{
    switch (rt_ringbuffer_status(rb))
    {
    case RT_RINGBUFFER_EMPTY:
        return 0;
    case RT_RINGBUFFER_FULL:
        return rb->buffer_size;
    case RT_RINGBUFFER_HALFFULL:
    default:
    {
        rt_size_t wi = rb->write_index, ri = rb->read_index;

        /* 
         * 计算数据长度：
         * - 如果写索引大于读索引，数据长度 = 写索引 - 读索引
         * - 如果写索引小于读索引（回绕），数据长度 = 缓冲区大小 - (读索引 - 写索引)
         */
        if (wi > ri)
            return wi - ri;
        else
            return rb->buffer_size - (ri - wi);
    }
    }
}

/*============================================================================*/
/*                              动态内存管理（可选）                            */
/*============================================================================*/

#ifdef RT_USING_HEAP

/**
 * @brief   动态创建环形缓冲区
 *
 * @param   size    缓冲区大小（字节）
 *
 * @return  成功返回环形缓冲区指针，失败返回RT_NULL
 */
struct rt_ringbuffer *rt_ringbuffer_create(rt_uint16_t size)
{
    struct rt_ringbuffer *rb;
    rt_uint8_t *pool;

    RT_ASSERT(size > 0);

    /* 对齐大小 */
    size = RT_ALIGN_DOWN(size, RT_ALIGN_SIZE);

    /* 分配控制块内存 */
    rb = (struct rt_ringbuffer *)rt_malloc(sizeof(struct rt_ringbuffer));
    if (rb == RT_NULL)
        goto exit;

    /* 分配缓冲区内存 */
    pool = (rt_uint8_t *)rt_malloc(size);
    if (pool == RT_NULL)
    {
        rt_free(rb);
        rb = RT_NULL;
        goto exit;
    }
    
    /* 初始化环形缓冲区 */
    rt_ringbuffer_init(rb, pool, size);

exit:
    return rb;
}

/**
 * @brief   销毁动态创建的环形缓冲区
 *
 * @param   rb      环形缓冲区控制块指针
 */
void rt_ringbuffer_destroy(struct rt_ringbuffer *rb)
{
    RT_ASSERT(rb != RT_NULL);

    /* 释放缓冲区内存和控制块内存 */
    rt_free(rb->buffer_ptr);
    rt_free(rb);
}

#endif
