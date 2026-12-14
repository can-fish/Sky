#include "code/common/sky_shared.h"

/*
 * 共享区唯一实例。上电清零即合法初始态：
 * 队列 head/tail 为 0 = 空，快照 seq 为 0 = 尚无数据。
 * W3 复核：迁入 LSL 非缓存段（见 sky_shared.h 头注）。
 */

sky_shared_t g_sky_shared;

/* sky_sync.h 占位屏障的恒零变量 */
volatile uint32_t g_sky_barrier_scratch = 0u;
