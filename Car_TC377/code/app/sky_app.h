#ifndef SKY_APP_H
#define SKY_APP_H

#include <stdint.h>

typedef enum {
    SKY_APP_BOOT = 0,
    SKY_APP_SELF_TEST,
    SKY_APP_STANDBY,
    SKY_APP_RUN,
    SKY_APP_FINISHED,
    SKY_APP_FAULT
} sky_app_state_t;

/* 事件仅本周期有效。S2、正式启停与赛程完成可独立提供事件。 */
typedef struct {
    uint8_t ready;
    uint8_t start;
    uint8_t stop;
    uint8_t finished;
    uint8_t fault;
    uint8_t reset;
} sky_app_events_t;

sky_app_state_t sky_app_step(sky_app_state_t state, sky_app_events_t events);

#endif
