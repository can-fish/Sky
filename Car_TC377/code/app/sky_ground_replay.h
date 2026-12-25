#ifndef SKY_GROUND_REPLAY_H
#define SKY_GROUND_REPLAY_H

#include "code/estimator/sky_ground.h"
#include "code/mission/sky_route.h"

typedef struct {
    sky_ground_t ground;
    sky_heading_t heading;
    sky_attitude_t attitude;
    sky_gps_t gps;
    sky_wheel_obs_t wheel;
    sky_route_t route;
    sky_course_t course;
    uint32_t base_us, sample_us, index, predictions;
    uint32_t dropped;
    uint8_t done, failed, uart_ready;
    uint16_t remaining;
    const char *pending;
    char line[128];
} sky_ground_replay_t;

void sky_ground_replay_init(sky_ground_replay_t *r, uint32_t now_us);
void sky_ground_replay_poll(sky_ground_replay_t *r, uint32_t now_us);

#endif
