#ifndef BLDC_MONITOR_H
#define BLDC_MONITOR_H

#include <stdint.h>
#include <math.h>

/* Board divider: 10k pull-up, motor NTC 10k at 25 C, B=3950.
 * Reserve both ADC rails for cable faults. Never turn a short into 27 C. */
static inline uint8_t bldc_ntc_valid(uint16_t raw)
{
    return raw > 16u && raw < 4079u;
}

static inline float bldc_ntc_celsius(uint16_t raw)
{
    if (!bldc_ntc_valid(raw)) { return -273.15f; }
    float ratio = (float)raw / (4095.0f - (float)raw);
    return 1.0f / (1.0f / 298.15f + logf(ratio) / 3950.0f) - 273.15f;
}

static inline uint8_t bldc_ntc_trip(uint16_t raw, float celsius, float limit)
{
    return !bldc_ntc_valid(raw) || !(celsius < limit);
}

typedef struct { float a, b, c; } bldc_phase_peaks_t;

/* Absolute sample maxima, not cycle-by-cycle current limits. */
static inline void bldc_phase_observe(volatile bldc_phase_peaks_t *p, float a, float b, float c)
{
    if (a < 0.0f) { a = -a; }
    if (b < 0.0f) { b = -b; }
    if (c < 0.0f) { c = -c; }
    if (a > p->a) { p->a = a; }
    if (b > p->b) { p->b = b; }
    if (c > p->c) { p->c = c; }
}

#endif
