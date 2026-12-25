#include "bldc_pwm_guard.h"

/* Bench limits pending scope measurements. TIM2 uses CMU_CLK0 at 100 MHz.
 * Never convert an idle pin level to a duty. 1 per mille is ~96 ticks
 * after quantization on the TC377. The GTM motor period is 5000 ticks. */
#define PERIOD_MIN       95000u
#define PERIOD_MAX      105000u
#define DUTY_LOAD         5000u
#define DUTY_LIMIT         400u
#define TIMEOUT_MS           3u
#define ARM_SAMPLES         20u
#define START_FRAMES         2u
#define STOP_FRAMES          5u

static void lock(volatile pwm_guard_t *g, pwm_fault_t reason, uint32_t now)
{
    g->phase = PWM_LOCKED;
    g->request = 0u;
    g->quiet = 0u;
    g->neutral = 0u;
    g->high_samples = 0u;
    if (g->fault == PWM_FAULT_NONE) {
        g->fault = reason;
        g->fault_time = now;
    }
}

void pwm_guard_init(volatile pwm_guard_t *g, uint32_t ticks_per_ms, uint32_t now)
{
    *g = (pwm_guard_t){0};
    g->last_service = now;
    if (!ticks_per_ms || ticks_per_ms > UINT32_MAX / TIMEOUT_MS) {
        lock(g, PWM_FAULT_CLOCK, now);
        return;
    }
    g->timeout_ticks = ticks_per_ms * TIMEOUT_MS;
}

void pwm_guard_capture(volatile pwm_guard_t *g, uint32_t now, uint32_t period,
                       uint32_t high, uint8_t coherent)
{
    g->quiet = 0u;
    g->high_samples = 0u;
    if (g->phase == PWM_LOCKED) { return; }
    if (g->phase == PWM_READY) {
        /* First rising edge after DC low may include the whole idle gap. */
        g->phase = PWM_SYNC;
        g->last_edge = now;
        g->neutral = 0u;
        return;
    }
    if (now - g->last_edge >= g->timeout_ticks) {
        lock(g, PWM_FAULT_TIMEOUT, now);
        return;
    }
    if (!coherent) {
        lock(g, PWM_FAULT_CAPTURE, now);
        return;
    }
    if (period < PERIOD_MIN || period > PERIOD_MAX) {
        lock(g, PWM_FAULT_PERIOD, now);
        return;
    }
    /* Bound operands before multiplication. Allow 0.7..80.25 per mille
     * on the wire, always clamp the motor request to 80 per mille. */
    if (high >= period || high * 10000u < period * 7u || high * 4000u > period * 321u) {
        lock(g, PWM_FAULT_WIDTH, now);
        return;
    }
    uint8_t neutral = high * 10000u <= period * 13u;
    if (g->phase == PWM_SYNC && !neutral) {
        /* A resumed running waveform cannot substitute for a fresh ramp. */
        if (g->neutral < START_FRAMES || high * 10000u < period * 17u ||
            high * 10000u > period * 23u) {
            lock(g, PWM_FAULT_START, now);
            return;
        }
        g->phase = PWM_ACTIVE;
    }
    if (!neutral) { g->neutral = 0u; }
    else if (g->neutral < STOP_FRAMES) { ++g->neutral; }
    g->last_edge = now;
    g->period = period;
    g->high = high;
    ++g->accepted;
    uint32_t duty = high * DUTY_LOAD / period;
    g->request = (uint16_t)(duty > DUTY_LIMIT ? DUTY_LIMIT : duty);
}

uint16_t pwm_guard_service(volatile pwm_guard_t *g, uint32_t now, uint8_t enabled,
                           uint8_t line_high, uint8_t inhibit)
{
    uint32_t elapsed = now - g->last_service;
    g->last_service = now;
    if (!g->timeout_ticks) { return 0u; }
    if (!elapsed) {
        /* Two 1 ms interrupts with the same STM value cannot prove freshness. */
        g->timeout_ticks = 0u;
        lock(g, PWM_FAULT_CLOCK, now);
    } else if (elapsed >= g->timeout_ticks) {
        lock(g, PWM_FAULT_SERVICE, now);
    } else if (inhibit) {
        lock(g, PWM_FAULT_INHIBIT, now);
    } else if (g->phase == PWM_LOCKED) {
        /* Boot and faults require EN off at idle, then an explicit EN on.
         * Any capture while disabled cancels the quiet interval. */
        if (line_high) { g->quiet = 0u; }
        else if (!enabled) {
            if (g->quiet < ARM_SAMPLES) { ++g->quiet; }
        } else {
            if (g->quiet == ARM_SAMPLES) {
                g->phase = PWM_READY;
                g->fault = PWM_FAULT_NONE;
                g->fault_time = 0u;
            }
            g->quiet = 0u;
        }
    } else if (!enabled) {
        lock(g, PWM_FAULT_ENABLE, now);
    } else if (g->phase == PWM_READY) {
        if (!line_high) { g->high_samples = 0u; }
        else if (++g->high_samples >= TIMEOUT_MS) { lock(g, PWM_FAULT_HIGH, now); }
    } else if (now - g->last_edge >= g->timeout_ticks) {
        /* Normal S2 stop sends ~10 ms of 1 per mille before DC low.
         * Require the startup sequence again even after a normal stop. */
        if (!line_high && g->neutral >= STOP_FRAMES) {
            g->request = 0u;
            g->phase = PWM_READY;
            g->neutral = 0u;
        } else {
            lock(g, line_high ? PWM_FAULT_HIGH : PWM_FAULT_TIMEOUT, now);
        }
    }
    return g->phase == PWM_ACTIVE ? g->request : 0u;
}
