#ifndef CAR_CODE_COMMON_SKY_SYNC_H
#define CAR_CODE_COMMON_SKY_SYNC_H

#include <stdint.h>

/*
 * 仅用于自然对齐的共享 32 位字。TASKING 上要求同一个非缓存地址，
 * 发布前/获取后用 DSYNC 排序，槽位交换使用单条原子 SWAP.W。
 * 主机测试使用 GCC/Clang 原子操作，不能用 volatile 读代替同步。
 */
static inline uint32_t sky_load_acquire(const volatile uint32_t *p)
{
#if defined(__TASKING__)
    uint32_t value = *p;
    __dsync();
    return value;
#else
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
#endif
}

static inline void sky_store_release(volatile uint32_t *p, uint32_t value)
{
#if defined(__TASKING__)
    __dsync();
    *p = value;
#else
    __atomic_store_n(p, value, __ATOMIC_RELEASE);
#endif
}

static inline uint32_t sky_exchange(volatile uint32_t *p, uint32_t value)
{
#if defined(__TASKING__)
    uint32_t previous;
    __dsync();
    previous = __swap((void *)p, value);
    __dsync();
    return previous;
#else
    return __atomic_exchange_n(p, value, __ATOMIC_ACQ_REL);
#endif
}

#endif /* CAR_CODE_COMMON_SKY_SYNC_H */
