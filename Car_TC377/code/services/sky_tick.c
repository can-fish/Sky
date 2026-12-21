#include "code/services/sky_tick.h"

#include "Stm/Std/IfxStm.h"

static uint32_t s_last;

void sky_tick_reset(void)
{
    s_last = (uint32_t)IfxStm_get(&MODULE_STM0);
}

int sky_tick_10ms_elapsed(void)
{
    uint32_t now   = (uint32_t)IfxStm_get(&MODULE_STM0);
    uint32_t delta = (uint32_t)IfxStm_getTicksFromMilliseconds(&MODULE_STM0, 10u);

    /* u32 减法自然处理计数回绕 */
    if ((uint32_t)(now - s_last) >= delta)
    {
        s_last = now;
        return 1;
    }
    return 0;
}

uint32_t sky_tick_now_us(void)
{
    /* STM0 固定 100 MHz：整除换算成微秒，64 位计数保证回绕落在 2^32 微秒处 */
    return (uint32_t)(IfxStm_get(&MODULE_STM0) / 100u);
}
