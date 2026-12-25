#include "code/services/sky_time.h"
#include "Stm/Std/IfxStm.h"

static uint32_t ticks_per_us;

void sky_time_init(void)
{
    ticks_per_us = (uint32_t)IfxStm_getTicksFromMicroseconds(&MODULE_STM0, 1u);
}

uint8_t sky_time_ready(void)
{
    return ticks_per_us != 0u;
}

uint32_t sky_time_us(void)
{
    /* 先对完整 STM 计数换算，再截成 u32，避免 TIM0 低 32 位回绕时跳时。 */
    return ticks_per_us ? (uint32_t)(IfxStm_get(&MODULE_STM0) / ticks_per_us) : 0u;
}
