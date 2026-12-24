#ifndef CAR_CODE_COMMON_SKY_SNAPSHOT_H
#define CAR_CODE_COMMON_SKY_SNAPSHOT_H

#include "code/common/sky_sync.h"

/*
 * 单生产者、单消费者。不可由多个核或任务同时读同一个快照。
 * 三个槽各有唯一所有者。发布者只写自己的槽，读者只取自己的槽，
 * 双方原子交换中间槽。生产快于消费时允许跳帧，绝不覆写读者持有的槽。
 *
 * 零初始化即可。槽编号 1、2、3，初始依次归写者、读者、中间槽。
 * 中间字低两位为槽号，位 2 表示有新数据。只有读者会清除新数据标志。
 * read 首次发布前返回 0，此后可重复读同一份，时效由原始时间戳判断。
 */
#define SKY_SNAPSHOT_NEW  4u
#define SKY_SNAPSHOT_SLOT 3u

#define SKY_SNAPSHOT_DEFINE(name, T)                                           \
typedef struct {                                                               \
    volatile uint32_t middle;                                                  \
    uint32_t writer; /* 仅生产者访问 */                                        \
    uint32_t reader; /* 仅消费者访问 */                                        \
    T slots[3];                                                                \
} name##_t;                                                                    \
                                                                               \
static inline void name##_publish(name##_t *s, const T *v)                     \
{                                                                              \
    uint32_t slot = s->writer ? s->writer : 1u;                                \
    uint32_t old;                                                              \
    s->slots[slot - 1u] = *v;                                                  \
    old = sky_exchange(&s->middle, slot | SKY_SNAPSHOT_NEW);                   \
    s->writer = old ? (old & SKY_SNAPSHOT_SLOT) : 3u;                          \
}                                                                              \
                                                                               \
static inline int name##_read(name##_t *s, T *out)                             \
{                                                                              \
    if (sky_load_acquire(&s->middle) & SKY_SNAPSHOT_NEW) {                     \
        uint32_t give = s->reader ? s->reader : 2u;                            \
        s->reader = sky_exchange(&s->middle, give) & SKY_SNAPSHOT_SLOT;        \
    }                                                                          \
    if (!s->reader) {                                                          \
        return 0;                                                              \
    }                                                                          \
    *out = s->slots[s->reader - 1u];                                           \
    return 1;                                                                  \
}

#endif /* CAR_CODE_COMMON_SKY_SNAPSHOT_H */
