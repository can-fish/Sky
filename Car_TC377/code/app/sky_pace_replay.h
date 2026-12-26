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
    int32_t origin_x, lane_y;
    int8_t direction;
    uint8_t order[4];
    uint32_t ticks;
} sky_pace_replay_t;

extern const uint8_t sky_pace_demo[4];
/* 复用越野场景。只重建路线，不重置传感器、车姿或赛程。end_mm=0 取默认末点。 */
uint8_t sky_pace_layout(sky_pace_replay_t *r, int32_t origin_x, int32_t lane_y,
                        int8_t direction, int32_t end_mm);
uint8_t sky_pace_scene_step(sky_pace_replay_t *r);
void sky_pace_replay_init(sky_pace_replay_t *r, const uint8_t order[4], uint32_t now_us);
void sky_pace_replay_poll(sky_pace_replay_t *r, uint32_t now_us);

#endif
