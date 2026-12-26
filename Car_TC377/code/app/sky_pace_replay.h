#ifndef SKY_PACE_REPLAY_H
#define SKY_PACE_REPLAY_H

#include "code/app/sky_slalom_replay.h"
#include "code/mission/sky_pace.h"

typedef struct {
    sky_track_replay_t sim;
    sky_route_point_t path[SKY_ROUTE_MAX_POINTS];
    sky_slalom_plan_t plan;
    sky_slalom_check_t check;
    sky_vision_obs_t vision;
    sky_pace_t pace;
    int32_t entry[2], exit[2];  /* 本方向的模拟场地真值，仅用于生成观测和事件 */
    uint8_t order[4];
    uint32_t ticks;
} sky_pace_replay_t;

extern const uint8_t sky_pace_demo[4];
void sky_pace_replay_init(sky_pace_replay_t *r, const uint8_t order[4], uint32_t now_us);
void sky_pace_replay_poll(sky_pace_replay_t *r, uint32_t now_us);

#endif
