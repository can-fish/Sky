#include "code/app/sky_track_replay.h"
#include "code/app/sky_replay_line.h"
#include "code/bsp/sky_uart.h"
#include "code/services/sky_periodic.h"
#include <math.h>

/* 直线、半径 2 m 右弯、连续左/右/左弯、出口直线。标记只占用路线槽位，
 * 不合成项目进出、穿隙、飞跃及完赛事件。 */
static const sky_route_point_t path[] = {
    {0, 0, SKY_R_VIA}, {0, 6000, SKY_R_ENTRY},
    {68, 6518, SKY_R_VIA}, {268, 7000, SKY_R_VIA}, {586, 7414, SKY_R_VIA},
    {1000, 7732, SKY_R_VIA}, {1482, 7932, SKY_R_VIA}, {2000, 8000, SKY_R_VIA},
    {5000, 8000, SKY_R_ENTRY}, {5518, 8068, SKY_R_VIA}, {6000, 8268, SKY_R_VIA},
    {6414, 8586, SKY_R_VIA}, {6828, 8904, SKY_R_VIA}, {7311, 9103, SKY_R_VIA},
    {7828, 9172, SKY_R_VIA}, {8346, 9103, SKY_R_VIA}, {8828, 8904, SKY_R_VIA},
    {9243, 8586, SKY_R_VIA}, {9657, 8268, SKY_R_VIA}, {10139, 8068, SKY_R_VIA},
    {10657, 8000, SKY_R_VIA}, {15000, 8000, SKY_R_FLIGHT}
};

static int32_t nearest(float value)
{
    return (int32_t)(value + (value < 0.0f ? -0.5f : 0.5f));
}

void sky_track_replay_init(sky_track_replay_t *r, uint32_t now_us)
{
    /* 先直行两秒供 GPS 航迹对准，到达路线起始断面时向右偏 400 mm。 */
    *r = (sky_track_replay_t){ .base_us = now_us, .sample_us = now_us,
                               .x_mm = 400.0f, .y_mm = -3600.0f, .speed_mm_s = 1800 };
    r->uart_ready = sky_uart_init();
    sky_course_event_t start = { .seq = 1u, .t_us = now_us, .kind = SKY_E_START, .confirmed = 1u };
    if (!sky_ground_init(&r->ground, 0, 0) ||
        !sky_route_init(&r->route, path, sizeof(path) / sizeof(path[0]), 0u) ||
        sky_course_apply(&r->course, &start, now_us) != SKY_C_OK) {
        r->failed = r->done = 1u;
    }
}

/* 速度为独立的时间脚本。横向运动完全由上一拍等效前轮角决定，不引用目标轨迹。 */
static float drive_model(sky_track_replay_t *r, int32_t target)
{
    if (r->speed_mm_s < target) { r->speed_mm_s += 5; }
    if (r->speed_mm_s > target) { r->speed_mm_s -= 5; }
    /* 一阶转向滞后 50 ms，单轨运动学按中点方向积分。 */
    r->wheel_rad += (0.001f * (float)r->track.steer_mrad - r->wheel_rad) * (5.0f / 55.0f);
    float rate = (float)r->speed_mm_s * tanf(r->wheel_rad) / SKY_TRACK_WHEELBASE_MM;
    float mid = r->yaw_rad + rate * 0.0025f;
    float ds = (float)r->speed_mm_s * 0.005f;
    r->x_mm += ds * sinf(mid);
    r->y_mm += ds * cosf(mid);
    r->yaw_rad += rate * 0.005f;
    return rate;
}

/* 200 Hz IMU、50 Hz 轮速、1 Hz GPS。模拟轮速高估 0.5%，GPS 经纬度量化到 1e-7 度。 */
static void sensors(sky_track_replay_t *r, float rate)
{
    const unsigned up = SKY_IMU_GRAVITY_AXIS < 0 ? -SKY_IMU_GRAVITY_AXIS : SKY_IMU_GRAVITY_AXIS;
    const int sign = SKY_IMU_GRAVITY_AXIS < 0 ? -1 : 1;
    uint32_t t = r->sample_us;
    sky_imu_t imu = { .seq = r->index, .zero_seq = 1u, .t_sample_us = t,
                      .valid = 1u, .gyro_zero = 1u };
    imu.acc_mg[up - 1u] = imu.rest_mg[up - 1u] = sign * 1000;
    imu.gyro_mdps[up - 1u] = -sign * nearest(rate * 57295.7795f);
    sky_attitude_update(&r->attitude, &imu, t, 0u);
    if (r->index % 4u == 1u) {
        r->wheel = (sky_wheel_obs_t){ .seq = r->wheel.seq + 1u, .t_us = t, .valid = 1u,
                                      .speed_mm_s = r->speed_mm_s + r->speed_mm_s / 200 };
    }
    if (r->index % 200u == 0u) {
        int32_t course = nearest(r->yaw_rad * 5729.578f) % 36000;
        if (course < 0) { course += 36000; }
        r->gps.fix = (sky_gps_fix_t){
            .lat_e7 = nearest(r->y_mm / 11.119493f), .lon_e7 = nearest(r->x_mm / 11.119493f),
            .speed_mm_s = (uint32_t)r->speed_mm_s, .course_cdeg = (uint16_t)course,
            .quality = 1u, .utc_ms = r->index * 5u, .valid = 1u, .speed_valid = 1u, .course_valid = 1u
        };
        r->gps.have_gga = r->gps.have_rmc = 1u;
        r->gps.state = SKY_GPS_OK;
        r->gps.t_sample_us = t;
        ++r->gps.seq;
    }
    sky_heading_update(&r->heading, &r->attitude, &r->gps, t, 1u);
}

void sky_track_model_step(sky_track_replay_t *r, int32_t target_mm_s, uint8_t grounded)
{
    ++r->index;
    r->sample_us += 5000u;
    float rate = 0.0f;
    if (grounded) {
        rate = drive_model(r, target_mm_s);
    } else {
        r->speed_mm_s = target_mm_s;
        r->x_mm += 0.005f * target_mm_s * sinf(r->yaw_rad);
        r->y_mm += 0.005f * target_mm_s * cosf(r->yaw_rad);
    }
    sensors(r, rate);
    sky_ground_input_t in = { .gps = &r->gps, .heading = &r->heading,
                              .wheel = &r->wheel, .grounded = grounded };
    sky_ground_update(&r->ground, &in, r->sample_us);
}

uint8_t sky_track_sim_step(sky_track_replay_t *r, int32_t target_mm_s)
{
    sky_track_model_step(r, target_mm_s, 1u);
    sky_route_result_t projection = sky_route_update(&r->route, &r->course, &r->ground.fused, r->sample_us);
    if (r->index < 400u) { return projection == SKY_R_NO_POS; }
    if (projection != SKY_R_OK) {
        r->track = (sky_track_t){ .status = SKY_TRACK_BAD_ROUTE };
        return 0u;
    }
    if (r->index % 2u == 0u) {
        sky_track_status_t result = sky_track_update(&r->track, &r->route, &r->course,
                                                     &r->ground.fused, r->sample_us);
        if (result == SKY_TRACK_END) {
            r->done = 1u;
            return 1u;
        }
        if (result != SKY_TRACK_OK) { return 0u; }
    }
    return 1u;
}

static uint8_t step(sky_track_replay_t *r)
{
    uint32_t i = r->index + 1u;
    int32_t target = i < 800u ? 1800 : i < 1300u ? 2400 : i < 2150u ? 1600 : 2800;
    if (i > 5000u || !sky_track_sim_step(r, target)) { return 0u; }
    return !r->done || (fabsf(r->x_mm - 15000.0f) < 200.0f && fabsf(r->y_mm - 8000.0f) < 100.0f);
}

static void field(sky_track_replay_t *r, const char *name, int32_t value)
{
    sky_replay_field(r->line, sizeof(r->line), &r->remaining, name, value);
}

static void report(sky_track_replay_t *r)
{
    if (r->remaining) { ++r->dropped; return; }
    if (r->done || !r->track.valid) {
        r->pending = r->failed ? "TRACK V0.17 REPLAY FAIL\r\n" :
                     r->done ? "TRACK V0.17 REPLAY FINISH\r\n" : "TRACK WAIT HEADING\r\n";
        r->remaining = (uint16_t)strlen(r->pending);
        return;
    }
    field(r, "TRACK ms=", (int32_t)r->index * 5);
    field(r, " s_mm=", (int32_t)r->route.fix.along_mm);
    field(r, " lat_mm=", r->route.fix.lateral_mm);
    field(r, " look_mm=", (int32_t)r->track.look_mm);
    field(r, " steer_mrad=", r->track.steer_mrad);
    r->line[r->remaining++] = '\r';
    r->line[r->remaining++] = '\n';
    r->pending = r->line;
}

void sky_track_replay_poll(sky_track_replay_t *r, uint32_t now_us)
{
    if (sky_periodic_take(&r->base_us, now_us, r->done ? 1000000u : 5000u)) {
        if (!r->done && !step(r)) { r->failed = r->done = 1u; }
        if (r->uart_ready && (r->done || r->index % 100u == 0u)) { report(r); }
    }
    if (r->remaining) {
        uint16_t sent = sky_uart_try_write(r->pending, r->remaining);
        r->pending += sent;
        r->remaining -= sent;
    }
}
