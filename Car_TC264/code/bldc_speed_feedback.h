#ifndef BLDC_SPEED_FEEDBACK_H
#define BLDC_SPEED_FEEDBACK_H

#include <stdint.h>

/* BDS3650, four magnetic poles. Each electrical revolution has six sectors.
 * system_getval() returns the interval in 10 ns units, not raw CPU ticks. */
#define POLEPAIRS                 2u
#define BLDC_HALL_MIN_WAIT_TICKS  1100000u /* 11 ms at normal running speed */
#define BLDC_HALL_MAX_WAIT_TICKS  9000000u /* 90 ms, still >= 52 Hz on SPDOUT */

typedef struct {
    uint32_t interval;
    uint8_t primed;
} bldc_hall_t;

/* Only real Hall transitions renew this deadline, never the synthetic SPDOUT
 * periods. Allow two extra sector times for uneven spacing and load changes. */
static inline uint32_t bldc_hall_wait_ticks(uint32_t interval)
{
    if (!interval || interval >= BLDC_HALL_MAX_WAIT_TICKS / 3u)
        return BLDC_HALL_MAX_WAIT_TICKS;
    uint32_t wait = interval * 3u;
    return wait < BLDC_HALL_MIN_WAIT_TICKS ? BLDC_HALL_MIN_WAIT_TICKS : wait;
}

static inline uint32_t bldc_shaft_rpm(uint32_t ticks)
{
    if (!ticks || ticks >= BLDC_HALL_MAX_WAIT_TICKS) { return 0u; }
    return (100000000u * 10u / POLEPAIRS) / ticks;
}

static inline uint32_t bldc_hall_edge(volatile bldc_hall_t *hall, uint32_t ticks)
{
    /* Never measure from power-on or from a stopped, possibly wrapped timer. */
    uint32_t rpm = hall->primed ? bldc_shaft_rpm(ticks) : 0u;
    hall->primed = 1u;
    hall->interval = rpm ? ticks : 0u;
    return rpm;
}

static inline uint8_t bldc_hall_expired(volatile bldc_hall_t *hall, uint32_t age)
{
    if (age >= BLDC_HALL_MAX_WAIT_TICKS) { hall->primed = 0u; }
    if (!hall->interval || age >= bldc_hall_wait_ticks(hall->interval))
    {
        hall->interval = 0u;
        return 1u;
    }
    return 0u;
}

/* Preserve the existing signed SPDOUT encoding. The GPIO carries direction. */
static inline int32_t bldc_speed_signal(int32_t rpm)
{
    return (int32_t)(((int64_t)rpm * 19) / 20);
}

#endif
