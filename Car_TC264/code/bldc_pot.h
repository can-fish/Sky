#ifndef BLDC_POT_H
#define BLDC_POT_H
#include "../../Common/protocol/sky_driver_diag.h"

/* Standalone bench, 1 ms service. No automatic takeover from PWM. */
typedef struct {
    uint16_t duty;
    uint8_t armed,quiet,code;
} bldc_pot_t;

static inline uint16_t bldc_pot_step(bldc_pot_t *p, uint8_t selected, uint8_t enabled,
                                      uint8_t inhibit, uint8_t conflict, float value)
{
    if (!selected || inhibit || conflict || !(value>=0.0f && value<=1.0f))
    {
        *p=(bldc_pot_t){0};
        p->code=conflict ? DD_ADC_CONFLICT : DD_INHIBIT;
        return 0u;
    }
    if (!enabled)
    {
        p->armed=0;
        p->duty=0;
        if (value>0.04f) { p->quiet=0; }
        else if (p->quiet<100u) { ++p->quiet; }
        p->code=p->quiet==100u ? DD_ADC_WAIT : DD_ADC_ZERO;
        return 0u;
    }
    if (!p->armed)
    {
        p->armed=p->quiet==100u && value<=0.04f;
        p->quiet=0;
        if (!p->armed) { p->code=DD_REARM; return 0u; }
    }
    /* 5% deadband. Independent local ceiling: 400 / 5000 = 8%.
       Rising slope 1 count/ms. Lower commands take effect immediately. */
    uint16_t target=value<=0.05f ? 0u : (uint16_t)((value-0.05f)*(400.0f/0.95f));
    if (target>400u) { target=400u; }
    p->duty=target>p->duty ? (uint16_t)(p->duty+1u) : target;
    p->code=p->duty>10u ? DD_ADC_ACTIVE : DD_ADC_READY;
    return p->duty;
}
#endif
