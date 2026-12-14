#ifndef CAR_CODE_COMMON_SKY_SPSC_H
#define CAR_CODE_COMMON_SKY_SPSC_H

#include "code/common/sky_sync.h"

#include <stdint.h>

/*
 * 单生产者-单消费者环形队列（架构 §4.6 语义，逐条对应）：
 *   - 生产者独写 head，消费者独写 tail；索引为自然回绕的 u32 计数；
 *   - 容量 CAP_POW2 必须为 2 的幂，槽号 = 计数 & (N-1)；
 *   - 读写差按无符号计算，head - tail == N 为满；
 *   - 满：丢新并计数（铁律 1：丢新不丢旧，不得阻塞任何周期任务）；
 *   - 发布顺序：写槽 → release 屏障 → 写 head；取槽反向，见函数内注释。
 *
 * 用法：SKY_SPSC_DEFINE(名字, 元素类型, 容量) 生成 名字_t 类型与
 *       名字_push / 名字_pop 两个 static inline 函数。
 * 每份数据自带 seq + 时间戳（sky_contracts.h），队列只管搬运。
 */

#define SKY_SPSC_DEFINE(name, T, CAP_POW2)                                     \
typedef struct {                                                               \
    volatile uint32_t head;   /* 生产者独写 */                                  \
    volatile uint32_t tail;   /* 消费者独写 */                                  \
    uint32_t          dropped;/* 生产者独写：满丢新计数 */                        \
    T                 slots[(CAP_POW2)];                                       \
} name##_t;                                                                    \
                                                                               \
/* 返回 1 = 入队成功；0 = 满，新数据已丢并计数（不阻塞、不覆盖旧数据） */          \
static inline int name##_push(name##_t *q, const T *v)                          \
{                                                                              \
    uint32_t head = q->head;                                                    \
    uint32_t tail = q->tail;                                                    \
    sky_fence_acquire();   /* 先确认消费者已释放将复用的槽（tail 发布） */        \
    if ((uint32_t)(head - tail) >= (uint32_t)(CAP_POW2)) {                      \
        q->dropped++;                                                           \
        return 0;                                                               \
    }                                                                          \
    q->slots[head & ((uint32_t)(CAP_POW2) - 1u)] = *v;                          \
    sky_fence_release();   /* 槽内容写完，发布 head */                           \
    q->head = head + 1u;                                                        \
    return 1;                                                                   \
}                                                                              \
                                                                               \
/* 返回 1 = 取到一条；0 = 空（调用方立即返回，不得等待） */                        \
static inline int name##_pop(name##_t *q, T *out)                              \
{                                                                              \
    uint32_t tail = q->tail;                                                    \
    if (tail == q->head) {                                                      \
        return 0;                                                               \
    }                                                                          \
    sky_fence_acquire();   /* 确认 head 已发布，槽内容可读 */                     \
    *out = q->slots[tail & ((uint32_t)(CAP_POW2) - 1u)];                        \
    sky_fence_release();   /* 槽读完，发布 tail */                              \
    q->tail = tail + 1u;                                                        \
    return 1;                                                                   \
}

#endif /* CAR_CODE_COMMON_SKY_SPSC_H */
