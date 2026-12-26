#ifndef SKY_RACE_REPLAY_H
#define SKY_RACE_REPLAY_H

#include "code/app/sky_pace_replay.h"
#include "code/mission/sky_dispatch.h"

typedef enum {
    SKY_RACE_OK, SKY_RACE_SETUP, SKY_RACE_TIMEOUT, SKY_RACE_ROUTE, SKY_RACE_TRACK,
    SKY_RACE_SCENE, SKY_RACE_DISPATCH, SKY_RACE_TURN, SKY_RACE_WING
} sky_race_fault_t;

typedef struct {
    sky_pace_replay_t terrain;
    sky_dispatch_t dispatch;
    sky_dispatch_input_t input;
    sky_race_fault_t fault;
    sky_wing_intent_t requested;
    uint32_t wing_us;
    uint32_t runup_mm[2];
    uint16_t air_ticks;
    int32_t height_mm;
    float turn_min_mm;
    uint8_t passed_far;
} sky_race_replay_t;

void sky_race_replay_init(sky_race_replay_t *r, const uint8_t order[4], uint32_t now_us);
/* 供联合回放复用。wing_ready 必须对应上一帧的 requested，单步推进 5 ms。 */
sky_race_fault_t sky_race_step(sky_race_replay_t *r, uint8_t wing_ready);
void sky_race_abort(sky_race_replay_t *r, sky_race_fault_t fault);
void sky_race_replay_poll(sky_race_replay_t *r, uint32_t now_us);

#endif
