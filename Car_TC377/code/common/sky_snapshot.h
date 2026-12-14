#ifndef CAR_CODE_COMMON_SKY_SNAPSHOT_H
#define CAR_CODE_COMMON_SKY_SNAPSHOT_H

#include "code/common/sky_sync.h"

#include <stdint.h>

/*
 * 序号锁存快照（架构 §4 第 2 条：CPU0 每周期只读 CPU2 最新一份，
 * 不等待任何跨核队列空位）。
 *
 * 语义：
 *   - 发布者整份覆写 data，release 屏障后 seq+1（u32 自然回绕）；
 *   - 读取者先记 seq，拷贝 data，再核对 seq；不一致 = 撕裂读，返回 0 重读；
 *   - seq == 0 表示从未发布，读取返回 0（发布者首次发布后 seq ≥ 1）。
 *
 * 用法：SKY_SNAPSHOT_DEFINE(名字, 类型) 生成 名字_t 与
 *       名字_publish / 名字_read 两个 static inline 函数。
 */

#define SKY_SNAPSHOT_DEFINE(name, T)                                            \
typedef struct {                                                                \
    volatile uint32_t seq;   /* 发布序号；0 = 尚无数据 */                         \
    T                 data;                                                    \
} name##_t;                                                                     \
                                                                                \
static inline void name##_publish(name##_t *s, const T *v)                      \
{                                                                               \
    s->data = *v;                                                               \
    sky_fence_release();                                                        \
    s->seq = s->seq + 1u;                                                       \
}                                                                               \
                                                                                \
/* 返回 1 = 取到一致快照；0 = 无数据或撕裂读，调用方用上一份缓存或重读 */          \
static inline int name##_read(name##_t *s, T *out)                              \
{                                                                               \
    uint32_t s1 = s->seq;                                                       \
    if (s1 == 0u) {                                                             \
        return 0;                                                               \
    }                                                                           \
    sky_fence_acquire();                                                        \
    *out = s->data;                                                             \
    sky_fence_acquire();                                                        \
    if (s->seq != s1) {                                                         \
        return 0;                                                               \
    }                                                                           \
    return 1;                                                                   \
}

#endif /* CAR_CODE_COMMON_SKY_SNAPSHOT_H */
