#ifndef BLDC_PWM_GUARD_H
#define BLDC_PWM_GUARD_H

#include <stdint.h>

/* Paired link: 920/1080 us, 1..150 per mille, fixed DIR low.
 * All timestamps are low STM ticks. Both entry points run on CPU0 and
 * must be serialized. Only the 1 ms service can release a duty request. */
typedef enum {
    PWM_LOCKED = 0,
    PWM_READY,
    PWM_SYNC,
    PWM_ACTIVE
} pwm_phase_t;

typedef enum {
    PWM_FAULT_NONE = 0,
    PWM_FAULT_CLOCK,
    PWM_FAULT_INHIBIT,
    PWM_FAULT_ENABLE,
    PWM_FAULT_CAPTURE,
    PWM_FAULT_PERIOD,
    PWM_FAULT_WIDTH,
    PWM_FAULT_START,
    PWM_FAULT_TIMEOUT,
    PWM_FAULT_HIGH,
    PWM_FAULT_SERVICE,
    PWM_FAULT_HEARTBEAT
} pwm_fault_t;

typedef struct {
    pwm_phase_t phase;
    pwm_fault_t fault;
    uint32_t timeout_ticks;
    uint32_t last_service;
    uint32_t last_edge;
    uint32_t last_change;
    uint32_t heartbeat_ticks;
    uint8_t heartbeat_seen;
    uint32_t fault_time;
    uint32_t period;
    uint32_t high;
    uint32_t accepted;
    uint16_t request;
    uint8_t quiet;
    uint8_t neutral;
    uint8_t high_samples;
} pwm_guard_t;

void pwm_guard_init(volatile pwm_guard_t *g, uint32_t ticks_per_ms, uint32_t now);
void pwm_guard_capture(volatile pwm_guard_t *g, uint32_t now, uint32_t period,
                       uint32_t high, uint8_t coherent);
uint16_t pwm_guard_service(volatile pwm_guard_t *g, uint32_t now, uint8_t enabled,
                           uint8_t line_high, uint8_t inhibit);

#endif
