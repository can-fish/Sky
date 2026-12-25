#ifndef SKY_PERIODIC_H
#define SKY_PERIODIC_H

#include "code/common/sky_stamp.h"

/* 初始基准设为当前时刻，首个完整周期后触发。返回经过的周期数。
 * 迟到时保持原相位，调用方只执行一次，不能用同一笔输入补做历史采样。 */
static inline uint32_t sky_periodic_take(uint32_t *base_us, uint32_t now_us, uint32_t period_us)
{
    uint32_t elapsed = sky_age_us(now_us, *base_us);
    if (period_us == 0u || elapsed < period_us)
    {
        return 0u;
    }

    uint32_t periods = elapsed / period_us;
    *base_us += periods * period_us;
    return periods;
}

#endif
