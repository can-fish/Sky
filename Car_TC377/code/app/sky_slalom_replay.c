#include "code/app/sky_slalom_replay.h"
#include "code/app/sky_replay_line.h"
#include "code/bsp/sky_uart.h"
#include "code/services/sky_periodic.h"
#include <math.h>

/* 仅借用示意图的五桶四隙布局。坐标、包络、余量和速度均为软件仿真假设。 */
const sky_slalom_map_t sky_slalom_demo = {
    .entry = {0, 0}, .exit = {28800, 0},
    .cones = { {6000, -300}, {10200, 180}, {14400, -100}, {18600, 200}, {22800, -150} },
    .count = 5u, .shape = {350, 130, 240, 250, 50, 900, 120, 100}, .offset_mm = 1500
};

static uint8_t event(sky_slalom_replay_t *r, sky_course_kind_t kind)
{
    sky_track_replay_t *s = &r->sim;
    sky_course_event_t e = {
        .seq = s->course.last_seq + 1u, .t_us = s->sample_us, .confirmed = 1u,
        .kind = kind, .element = SKY_ELEMENT_CONES, .gaps = (uint8_t)(r->map.count - 1u),
        .gap = r->check.passed, .side = r->check.last_side
    };
    return sky_course_apply(&s->course, &e, s->sample_us) == SKY_C_OK;
}

static void stop(sky_slalom_replay_t *r)
{
    r->sim.failed = r->sim.done = 1u;
    r->sim.track.valid = 0u;
    r->sim.track.steer_mrad = r->sim.track.desired_mrad = 0;
    (void)event(r, SKY_E_STOP);
}

void sky_slalom_replay_init(sky_slalom_replay_t *r, const sky_slalom_map_t *map, uint32_t now_us)
{
    memset(r, 0, sizeof(*r));
    sky_track_replay_t *s = &r->sim;
    s->base_us = s->sample_us = now_us;
    s->uart_ready = sky_uart_init();
    r->planning = sky_slalom_plan(&r->plan, map);
    if (r->planning != SKY_SLALOM_OK) { stop(r); return; }
    r->map = *map;
    float dx = (float)(map->exit.x - map->entry.x), dy = (float)(map->exit.y - map->entry.y);
    float length = sqrtf(dx * dx + dy * dy);
    r->ux = dx / length;
    r->uy = dy / length;
    s->speed_mm_s = 1600;
    s->yaw_rad = atan2f(dx, dy);
    s->x_mm = (float)map->entry.x - 3200.0f * r->ux;
    s->y_mm = (float)map->entry.y - 3200.0f * r->uy;
    /* 出口外再跟踪 800 mm。后轴到线不能直接证明车尾和翼尖已出区。 */
    sky_route_point_t *tail = &r->plan.points[r->plan.count++];
    tail->x_mm = map->exit.x + (int32_t)(800.0f * r->ux);
    tail->y_mm = map->exit.y + (int32_t)(800.0f * r->uy);
    tail->mark = SKY_R_VIA;
    if (!sky_ground_init(&s->ground, 0, 0) ||
        !sky_route_init_local(&s->route, r->plan.points, r->plan.count, 0u) || !event(r, SKY_E_START)) {
        stop(r);
    }
}

static uint8_t exited(const sky_slalom_replay_t *r)
{
    const sky_track_replay_t *s = &r->sim;
    const sky_envelope_t *e = &r->map.shape;
    float dx = s->x_mm - r->map.exit.x, dy = s->y_mm - r->map.exit.y;
    float along = dx * r->ux + dy * r->uy;
    float sn = sinf(s->yaw_rad), cs = cosf(s->yaw_rad);
    float forward = sn * r->ux + cs * r->uy;
    float right = fabsf(cs * r->ux - sn * r->uy);
    return forward > 0.995f && fabsf(dx * r->uy - dy * r->ux) < 150.0f &&
           along > forward * e->rear + right * e->half_width &&
           along > forward * e->wing_rear + right * e->half_span;
}

static uint8_t step(sky_slalom_replay_t *r)
{
    sky_track_replay_t *s = &r->sim;
    if (s->index >= 8000u || !sky_track_sim_step(s, 1600)) { return 0u; }
    sky_pose_t pose = { s->x_mm, s->y_mm, s->yaw_rad };
    if (sky_slalom_check(&r->check, &r->map, &r->plan, pose) != SKY_SLALOM_OK) { return 0u; }
    float along = (pose.x - r->map.entry.x) * r->ux + (pose.y - r->map.entry.y) * r->uy;
    if (s->course.phase == SKY_C_CRUISE && along >= 0.0f && !event(r, SKY_E_ENTER)) { return 0u; }
    if (r->check.passed != s->course.passed && !event(r, SKY_E_GAP)) { return 0u; }
    if (!s->done) { return 1u; }
    return s->track.status == SKY_TRACK_END && exited(r) && r->check.passed == r->map.count - 1u &&
           event(r, SKY_E_EXIT) && s->course.count == 1u;
}

static void field(sky_track_replay_t *s, const char *name, int32_t value)
{
    sky_replay_field(s->line, sizeof(s->line), &s->remaining, name, value);
}

static void report(sky_slalom_replay_t *r)
{
    sky_track_replay_t *s = &r->sim;
    if (s->remaining) { ++s->dropped; return; }
    if (s->done) {
        s->pending = s->failed ? "SLALOM V0.18 REPLAY FAIL\r\n" : "SLALOM V0.18 REPLAY FINISH\r\n";
        s->remaining = (uint16_t)strlen(s->pending);
        return;
    }
    field(s, "SLALOM ms=", (int32_t)s->index * 5);
    field(s, " gap=", r->check.passed);
    field(s, " side=", r->check.last_side);
    field(s, " body_mm=", (int32_t)r->check.minimum.body);
    field(s, " wing_mm=", (int32_t)r->check.minimum.wing);
    field(s, " left_mm=", (int32_t)r->check.minimum.left_tip);
    field(s, " right_mm=", (int32_t)r->check.minimum.right_tip);
    s->line[s->remaining++] = '\r';
    s->line[s->remaining++] = '\n';
    s->pending = s->line;
}

void sky_slalom_replay_poll(sky_slalom_replay_t *r, uint32_t now_us)
{
    sky_track_replay_t *s = &r->sim;
    if (sky_periodic_take(&s->base_us, now_us, s->done ? 1000000u : 5000u)) {
        uint8_t old = r->check.passed;
        if (!s->done && !step(r)) { stop(r); }
        if (s->uart_ready && (s->done || s->index % 100u == 0u || old != r->check.passed)) { report(r); }
    }
    if (s->remaining) {
        uint16_t n = sky_uart_try_write(s->pending, s->remaining);
        s->pending += n;
        s->remaining -= n;
    }
}
