#ifndef SKY_TRACK_REPLAY_H
#define SKY_TRACK_REPLAY_H

#include "code/control/sky_track.h"
#include "code/estimator/sky_ground.h"

typedef struct {
    sky_ground_t ground;
    sky_heading_t heading;
    sky_attitude_t attitude;
    sky_gps_t gps;
    sky_wheel_obs_t wheel;
    sky_course_t course;
    sky_route_t route;
    sky_track_t track;
    float x_mm, y_mm, yaw_rad, wheel_rad;    /* 后轴真值，只供传感器模型和测试使用 */
    int32_t speed_mm_s;
    uint32_t base_us, sample_us, index;
    uint32_t dropped;
    uint8_t done, failed, uart_ready;
    uint16_t remaining;
    const char *pending;
    char line[128];
} sky_track_replay_t;

void sky_track_replay_init(sky_track_replay_t *r, uint32_t now_us);
/* 仅推进车模、模拟传感器和融合。离地时由滑翔模型给出速度，禁用轮速推算。 */
void sky_track_model_step(sky_track_replay_t *r, int32_t speed_mm_s, uint8_t grounded);
/* 共用单轨模型、模拟传感器、位置融合、路线投影和控制器，每步 5 ms。 */
uint8_t sky_track_sim_step(sky_track_replay_t *r, int32_t target_mm_s);
void sky_track_replay_poll(sky_track_replay_t *r, uint32_t now_us);

#endif
