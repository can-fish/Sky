#ifndef SKY_SLALOM_REPLAY_H
#define SKY_SLALOM_REPLAY_H

#include "code/app/sky_track_replay.h"
#include "code/mission/sky_slalom.h"

typedef struct {
    sky_track_replay_t sim;
    sky_slalom_map_t map;
    sky_slalom_plan_t plan;
    sky_slalom_check_t check;
    sky_slalom_result_t planning;
    float ux, uy;
} sky_slalom_replay_t;

extern const sky_slalom_map_t sky_slalom_demo;
void sky_slalom_replay_init(sky_slalom_replay_t *r, const sky_slalom_map_t *map, uint32_t now_us);
void sky_slalom_replay_poll(sky_slalom_replay_t *r, uint32_t now_us);

#endif
