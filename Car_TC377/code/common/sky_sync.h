#ifndef CAR_CODE_COMMON_SKY_SYNC_H
#define CAR_CODE_COMMON_SKY_SYNC_H

#include <stdint.h>

/*
 * 跨核发布屏障（架构 §4 第 3 条、§4.6）：
 * 跨核共享区禁止仅凭 volatile 建立发布顺序，发布/读取一律经过这里。
 *
 * 占位实现说明（W3 板级 bring-up 复核）：
 *   当前为"编译器屏障"——通过 volatile 读阻止编译器重排，单核/主机仿真下
 *   语义正确；上板时需按架构 §4 第 3 条落实：
 *     1) 共享区放入 LSL 定义的非缓存区（Lcf_Tasking_Tricore_Tc.lsl）；
 *     2) 本文件换成 TriCore 真实屏障（dmax/dmin/mtcr 类），并实测发布顺序。
 *   见《项目总体架构》§4 第 3 条"定版前复核"。
 */

extern volatile uint32_t g_sky_barrier_scratch;   /* 定义于 sky_shared.c，恒为 0 */

/* 生产者：写完槽内容 → 发布索引之前调用 */
static inline void sky_fence_release(void)
{
    (void)g_sky_barrier_scratch;
}

/* 消费者：读到新索引 → 取槽内容之前调用 */
static inline void sky_fence_acquire(void)
{
    (void)g_sky_barrier_scratch;
}

#endif /* CAR_CODE_COMMON_SKY_SYNC_H */
