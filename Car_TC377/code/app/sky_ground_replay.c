#include "code/app/sky_ground_replay.h"
#include "code/app/sky_replay_line.h"
#include "code/bsp/sky_uart.h"
#include "code/services/sky_periodic.h"

/* 10 秒地面片段。先向北行驶对准，再向右转 90°，最后接近第一个入口。
 * 位置来自 GPS 和航位推算，路线只消费估计结果，不将航点当作观测回填。 */
static const sky_route_point_t path[] = {
    {0, 0, SKY_R_VIA}, {0, 4000, SKY_R_VIA}, {373, 4900, SKY_R_VIA},
    {1273, 5273, SKY_R_VIA}, {12273, 5273, SKY_R_ENTRY},
    {20000, 5273, SKY_R_ENTRY}, {40000, 5273, SKY_R_FLIGHT}
};

/* 赤道附近的虚拟场地，1 Hz。第 7 秒故意注入约 12 m 的东向定位跳变。 */
static const struct { int32_t lat_e7, lon_e7; } fixes[] = {
    {-180, 0}, {0, 0}, {180, 0}, {360, 0}, {474, 114},
    {474, 294}, {474, 1550}, {474, 654}, {474, 834}, {474, 1014}
};

void sky_ground_replay_init(sky_ground_replay_t *r, uint32_t now_us)
{
    *r = (sky_ground_replay_t){ .base_us = now_us, .sample_us = now_us };
    r->uart_ready = sky_uart_init();
    sky_course_event_t start = { .seq = 1u, .t_us = now_us, .kind = SKY_E_START, .confirmed = 1u };
    if (!sky_ground_init(&r->ground, 0, 0) ||
        !sky_route_init(&r->route, path, sizeof(path) / sizeof(path[0]), 0u) ||
        sky_course_apply(&r->course, &start, now_us) != SKY_C_OK) {
        r->failed = r->done = 1u;
    }
}

static void sensors(sky_ground_replay_t *r)
{
    const unsigned up = SKY_IMU_GRAVITY_AXIS < 0 ? -SKY_IMU_GRAVITY_AXIS : SKY_IMU_GRAVITY_AXIS;
    const int sign = SKY_IMU_GRAVITY_AXIS < 0 ? -1 : 1;
    const uint32_t t = r->sample_us;
    sky_imu_t imu = { .seq = r->index, .zero_seq = 1u, .t_sample_us = t,
                      .valid = 1u, .gyro_zero = 1u };
    imu.acc_mg[up - 1u] = imu.rest_mg[up - 1u] = sign * 1000;
    if (r->index > 800u && r->index <= 1000u) { imu.gyro_mdps[up - 1u] = -sign * 90000; }
    sky_attitude_update(&r->attitude, &imu, t, 0u);
    if (r->index % 200u == 0u) {
        unsigned i = r->index / 200u - 1u;
        r->gps.fix = (sky_gps_fix_t){ .lat_e7 = fixes[i].lat_e7, .lon_e7 = fixes[i].lon_e7,
            .speed_mm_s = 2000u, .course_cdeg = i < 4u ? 0u : 9000u, .quality = 1u,
            .utc_ms = (i + 1u) * 1000u, .valid = 1u, .speed_valid = 1u, .course_valid = 1u };
        r->gps.have_gga = r->gps.have_rmc = 1u;
        r->gps.state = SKY_GPS_OK;
        r->gps.t_sample_us = t;
        ++r->gps.seq;
    }
    /* 50 Hz 模拟轮速，故意高估 1%，便于观察 GPS 对累计误差的修正。 */
    if (r->index % 4u == 1u) {
        r->wheel = (sky_wheel_obs_t){ .seq = r->wheel.seq + 1u, .t_us = t,
                                      .speed_mm_s = 2020, .valid = 1u };
    }
    sky_heading_update(&r->heading, &r->attitude, &r->gps, t, 1u);
}

static uint8_t next_sample(sky_ground_replay_t *r)
{
    ++r->index;
    r->sample_us += 5000u;
    sensors(r);
    sky_ground_input_t in = { .gps = &r->gps, .heading = &r->heading,
                              .wheel = &r->wheel, .grounded = 1u };
    sky_ground_status_t state = sky_ground_update(&r->ground, &in, r->sample_us);
    sky_route_result_t route = sky_route_update(&r->route, &r->course, &r->ground.fused, r->sample_us);
    /* 两次独立航迹对准之前，路线不能获得有效位置。 */
    if (r->index < 400u) { return route == SKY_R_NO_POS && state == SKY_GROUND_NO_HEADING; }
    if (route != SKY_R_OK || !r->route.fix.has_entry || r->route.fix.entry_index != 4u) { return 0u; }
    if (state == SKY_GROUND_PREDICT) { ++r->predictions; }
    if (r->index == 200u * (sizeof(fixes) / sizeof(fixes[0]))) {
        r->done = 1u;
        return r->ground.corrections == 8u && r->ground.rejected == 1u && r->predictions == 1593u &&
               r->route.fix.segment == 3u && r->route.fix.remaining_mm > 850 &&
               r->route.fix.remaining_mm < 1100 && r->route.fix.lateral_mm > -100 &&
               r->route.fix.lateral_mm < 100;
    }
    return 1u;
}

static void field(sky_ground_replay_t *r, const char *name, int32_t value)
{
    sky_replay_field(r->line, sizeof(r->line), &r->remaining, name, value);
}

static void report(sky_ground_replay_t *r)
{
    if (r->remaining) { ++r->dropped; return; }
    if (r->done || !r->route.fix.valid) {
        r->pending = r->failed ? "GROUND V0.16 REPLAY FAIL\r\n" :
                     r->done ? "GROUND V0.16 REPLAY FINISH\r\n" : "GROUND WAIT HEADING\r\n";
        r->remaining = (uint16_t)strlen(r->pending);
        return;
    }
    field(r, "GROUND ms=", (int32_t)r->index * 5);
    field(r, " x=", r->ground.fused.x_mm);
    field(r, " y=", r->ground.fused.y_mm);
    field(r, " s_mm=", (int32_t)r->route.fix.along_mm);
    field(r, " left_mm=", r->route.fix.remaining_mm);
    field(r, " fixes=", (int32_t)r->ground.corrections);
    field(r, " rejected=", (int32_t)r->ground.rejected);
    r->line[r->remaining++] = '\r';
    r->line[r->remaining++] = '\n';
    r->pending = r->line;
}

void sky_ground_replay_poll(sky_ground_replay_t *r, uint32_t now_us)
{
    /* 迟到只推进一个模拟采样，不补跑历史任务，不用串口发送时刻替代采样时刻。 */
    if (sky_periodic_take(&r->base_us, now_us, r->done ? 1000000u : 5000u)) {
        if (!r->done && !next_sample(r)) { r->failed = r->done = 1u; }
        if (r->uart_ready && (r->done || r->index % 100u == 0u)) { report(r); }
    }
    if (r->remaining) {
        uint16_t sent = sky_uart_try_write(r->pending, r->remaining);
        r->pending += sent;
        r->remaining -= sent;
    }
}
