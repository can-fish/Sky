#ifndef SKY_TRIAL_CONTROL_H
#define SKY_TRIAL_CONTROL_H
#include "code/app/sky_bench.h"

/* CPU0 owns all ground observations, authorizations and deadlines. */
uint8_t sky_trial_selected(const sky_bench_t *b);
void sky_trial_observe(sky_bench_t *b, uint32_t now);
void sky_trial_control(sky_bench_t *b, sky_app_events_t *events, uint8_t cancel, uint32_t now);
void sky_trial_fault(sky_bench_t *b);

#endif
