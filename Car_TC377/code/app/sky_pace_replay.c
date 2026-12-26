#include "code/app/sky_pace_replay.h"
#include "code/app/sky_replay_line.h"
#include "code/bsp/sky_uart.h"
#include "code/services/sky_periodic.h"
#include <math.h>

const uint8_t sky_pace_demo[4] = {
    SKY_ELEMENT_RAMP, SKY_ELEMENT_BUMP, SKY_ELEMENT_GRASS, SKY_ELEMENT_CONES
};

static uint8_t event(sky_pace_replay_t *r, sky_course_kind_t kind, uint8_t element)
{
    sky_track_replay_t *s = &r->sim;
    sky_course_event_t e = {
        .seq = s->course.last_seq + 1u, .t_us = s->sample_us, .confirmed = 1u,
        .kind = kind, .leg = s->course.leg, .element = element,
        .gaps = (uint8_t)(sky_slalom_demo.count - 1u), .gap = r->check.passed,
        .side = r->check.last_side
    };
    return sky_course_apply(&s->course, &e, s->sample_us) == SKY_C_OK;
}

static void stop(sky_pace_replay_t *r)
{
    r->sim.failed = r->sim.done = 1u;
    r->sim.track = (sky_track_t){0};
    memset(&r->pace, 0, sizeof(r->pace));
    (void)event(r, SKY_E_STOP, 0u);
}

/* 每方向独立的东向局部场地。只在锥桶段嵌入 V0.18 路点，调速器看不到顺序表。 */
uint8_t sky_pace_layout(sky_pace_replay_t *r, int32_t origin_x, int32_t lane_y,
                        int8_t direction, int32_t end_mm)
{
    sky_track_replay_t *s = &r->sim;
    uint8_t leg = s->course.leg, n = 0u;
    if ((direction != 1 && direction != -1) || leg > 1u) { return 0u; }
    r->origin_x = origin_x;
    r->lane_y = lane_y;
    r->direction = direction;
    r->path[n++] = (sky_route_point_t){0, 0, SKY_R_VIA};
    if (leg) { r->path[n++] = (sky_route_point_t){1000, 0, SKY_R_FLIGHT}; }
    int32_t x = 10000;
    for (unsigned i = 0; i < 2u; ++i) {
        r->entry[i] = x;
        r->path[n++] = (sky_route_point_t){x, 0, SKY_R_ENTRY};
        if (r->order[2u * leg + i] == SKY_ELEMENT_CONES) {
            if (sky_slalom_plan(&r->plan, &sky_slalom_demo) != SKY_SLALOM_OK ||
                n + r->plan.count + 1u > SKY_ROUTE_MAX_POINTS) { return 0u; }
            for (unsigned j = 1u; j < r->plan.count; ++j) {
                r->path[n] = r->plan.points[j];
                r->path[n++].x_mm += x;
            }
            x += sky_slalom_demo.exit.x;
        } else {
            x += 6000;
        }
        r->exit[i] = x;
        x += 12000;
    }
    if (end_mm && end_mm <= r->exit[1]) { return 0u; }
    r->path[n++] = (sky_route_point_t){end_mm ? end_mm : x, 0, leg ? SKY_R_VIA : SKY_R_FLIGHT};
    for (unsigned i = 0; i < n; ++i) {
        r->path[i].x_mm = origin_x + direction * r->path[i].x_mm;
        r->path[i].y_mm = lane_y + direction * r->path[i].y_mm;
    }
    memset(&r->pace, 0, sizeof(r->pace));
    return sky_route_init(&s->route, r->path, n, leg);
}

static uint8_t leg_init(sky_pace_replay_t *r)
{
    sky_track_replay_t *s = &r->sim;
    s->heading = (sky_heading_t){0};
    memset(&s->attitude, 0, sizeof(s->attitude));
    memset(&s->gps, 0, sizeof(s->gps));
    s->wheel = (sky_wheel_obs_t){0};
    s->track = (sky_track_t){0};
    s->index = 0u;
    s->x_mm = -4000.0f; /* 直行 2 s 供航迹对准 */
    s->y_mm = s->wheel_rad = 0.0f;
    s->yaw_rad = 1.57079633f;
    s->speed_mm_s = SKY_PACE_CRUISE_MM_S;
    return sky_ground_init(&s->ground, 0, 0) && sky_pace_layout(r, 0, 0, 1, 0);
}

void sky_pace_replay_init(sky_pace_replay_t *r, const uint8_t order[4], uint32_t now_us)
{
    memset(r, 0, sizeof(*r));
    r->sim.base_us = r->sim.sample_us = now_us;
    r->sim.uart_ready = sky_uart_init();
    unsigned mask = 0u;
    for (unsigned i = 0; i < 4u; ++i) {
        if (!order || order[i] < SKY_ELEMENT_RAMP || order[i] > SKY_ELEMENT_CONES) { stop(r); return; }
        mask |= 1u << (order[i] - 1u);
        r->order[i] = order[i];
    }
    if (mask != 15u || !event(r, SKY_E_START, 0u) || !leg_init(r)) { stop(r); }
}

/* 边界标注只取车模真值，独立于融合里程、速度目标和识别投票。 */
static uint8_t boundaries(sky_pace_replay_t *r, unsigned slot, uint8_t e)
{
    sky_track_replay_t *s = &r->sim;
    float along = (s->x_mm - r->origin_x) * r->direction;
    float x = along - r->entry[slot];
    if (s->course.phase == SKY_C_CRUISE && x >= 0.0f && !event(r, SKY_E_ENTER, e)) { return 0u; }
    if (e == SKY_ELEMENT_CONES) {
        sky_pose_t pose = { x, (s->y_mm - r->lane_y) * r->direction,
                            s->yaw_rad - (r->direction < 0 ? 3.14159265f : 0.0f) };
        if (sky_slalom_check(&r->check, &sky_slalom_demo, &r->plan, pose) != SKY_SLALOM_OK ||
            (r->check.passed != s->course.passed && !event(r, SKY_E_GAP, e))) { return 0u; }
    }
    /* 直行出区，额外 400 mm 让车尾、翼尖通过。 */
    if (along < r->exit[slot] + 400.0f) { return 1u; }
    return fabsf(s->y_mm - r->lane_y) < 150.0f && sinf(s->yaw_rad) * r->direction > 0.995f &&
           event(r, SKY_E_EXIT, e);
}

static uint8_t next_leg(sky_pace_replay_t *r)
{
    sky_track_replay_t *s = &r->sim;
    if (s->course.leg) {
        if (!event(r, SKY_E_FINISH, 0u)) { return 0u; }
        s->done = 1u;
        s->track = (sky_track_t){0};
        memset(&r->pace, 0, sizeof(r->pace));
        return 1u;
    }
    /* 此回放只验证地面段。用 V0.14 的双向绕行标注连接两套场地坐标。 */
    return event(r, SKY_E_PREPARE, 0u) && event(r, SKY_E_BYPASS, 0u) &&
           event(r, SKY_E_SLOW, 0u) && event(r, SKY_E_TURN, 0u) &&
           event(r, SKY_E_ALIGN, 0u) && event(r, SKY_E_BYPASS, 0u) && leg_init(r);
}

uint8_t sky_pace_scene_step(sky_pace_replay_t *r)
{
    sky_track_replay_t *s = &r->sim;
    unsigned slot = s->course.count - 2u * s->course.leg;
    if (slot < 2u && !boundaries(r, slot, r->order[s->course.count])) { return 0u; }
    if (s->index % 4u) { return 1u; }

    slot = s->course.count - 2u * s->course.leg;
    uint8_t visible = slot < 2u && s->course.phase == SKY_C_CRUISE &&
                      (s->x_mm - r->origin_x) * r->direction >= r->entry[slot] - 7000.0f;
    r->vision = (sky_vision_obs_t){ .seq = r->vision.seq + 1u, .t_capture_us = s->sample_us,
        .valid = visible, .quality = visible ? 90u : 0u,
        .element = visible ? r->order[s->course.count] : SKY_ELEMENT_NONE };
    sky_pace_update(&r->pace, &s->course, &s->route, &s->ground.fused, &r->vision, s->sample_us);
    return r->pace.phase != SKY_PACE_STOP;
}

static uint8_t step(sky_pace_replay_t *r)
{
    sky_track_replay_t *s = &r->sim;
    int32_t target = s->index < 400u ? SKY_PACE_CRUISE_MM_S : r->pace.ref.v_mm_s;
    if (++r->ticks > 20000u || !sky_track_sim_step(s, target) || s->done) { return 0u; }
    if (s->index < 400u) { return 1u; }
    if (!sky_pace_scene_step(r)) { return 0u; }
    if (s->index % 4u) { return 1u; }
    unsigned slot = s->course.count - 2u * s->course.leg;
    if (slot == 2u && s->x_mm >= r->exit[1] + 6000.0f) {
        return r->pace.phase == SKY_PACE_CRUISE && s->speed_mm_s == SKY_PACE_CRUISE_MM_S && next_leg(r);
    }
    return 1u;
}

static void field(sky_track_replay_t *s, const char *name, int32_t value)
{
    sky_replay_field(s->line, sizeof(s->line), &s->remaining, name, value);
}

static void report(sky_pace_replay_t *r)
{
    sky_track_replay_t *s = &r->sim;
    if (s->remaining) { ++s->dropped; return; }
    if (s->done) {
        s->pending = s->failed ? "PACE V0.19 REPLAY FAIL\r\n" : "PACE V0.19 REPLAY FINISH\r\n";
        s->remaining = (uint16_t)strlen(s->pending);
        return;
    }
    field(s, "PACE ms=", (int32_t)r->ticks * 5);
    field(s, " leg=", s->course.leg);
    field(s, " obs=", r->vision.element);
    field(s, " elem=", r->pace.element);
    field(s, " phase=", r->pace.phase);
    field(s, " lead_mm=", r->pace.lead_mm);
    field(s, " ref=", r->pace.ref.v_mm_s);
    field(s, " v=", s->ground.fused.v_mm_s);
    s->line[s->remaining++] = '\r';
    s->line[s->remaining++] = '\n';
    s->pending = s->line;
}

void sky_pace_replay_poll(sky_pace_replay_t *r, uint32_t now_us)
{
    sky_track_replay_t *s = &r->sim;
    if (sky_periodic_take(&s->base_us, now_us, s->done ? 1000000u : 5000u)) {
        sky_pace_phase_t old = r->pace.phase;
        if (!s->done && !step(r)) { stop(r); }
        if (s->uart_ready && (s->done || (s->index >= 400u &&
            (old != r->pace.phase || s->index % 100u == 0u)))) { report(r); }
    }
    if (s->remaining) {
        uint16_t n = sky_uart_try_write(s->pending, s->remaining);
        s->pending += n;
        s->remaining -= n;
    }
}
