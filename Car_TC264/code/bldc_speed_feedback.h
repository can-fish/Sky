#ifndef BLDC_SPEED_FEEDBACK_H
#define BLDC_SPEED_FEEDBACK_H

#include <stdint.h>

/* BDS3650, four magnetic poles. Each electrical revolution has six sectors.
 * system_getval() returns the interval in 10 ns units, not raw CPU ticks. */
#define POLEPAIRS                 2u
#define BLDC_HALL_TIMEOUT_MS     11u  /* previous whole-ms check: > 10 */

static inline uint32_t bldc_shaft_rpm(uint32_t ticks)
{
    if (ticks == 0u || ticks >= BLDC_HALL_TIMEOUT_MS * 100000u) { return 0u; }
    return (100000000u * 10u / POLEPAIRS) / ticks;
}

/* Preserve the existing signed SPDOUT encoding. The GPIO carries direction. */
static inline int32_t bldc_speed_signal(int32_t rpm)
{
    return (int32_t)(((int64_t)rpm * 19) / 20);
}

#endif
