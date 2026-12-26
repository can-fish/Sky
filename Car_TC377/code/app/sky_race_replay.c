#include "code/app/sky_race_replay.h"
#include "code/app/sky_replay_line.h"
#include "code/bsp/sky_uart.h"
#include "code/services/sky_periodic.h"
#include <math.h>

/* 同一东、北坐标系，mm。全程保持车姿与传感器时钟。仅为分段交接验证场景。 */
#define NEAR_X 76000
#define FAR_X  82000
#define TURN_X 104000
#define RADIUS 2500
#define BACK_Y (-2 * RADIUS)
#define AIR_TICKS 600u

void sky_race_abort(sky_race_replay_t *r, sky_race_fault_t fault)
{
    sky_track_replay_t *s = &r->terrain.sim;
    r->fault = fault;
    s->failed = s->done = 1u;
    s->track = (sky_track_t){0};
    memset(&r->terrain.pace, 0, sizeof(r->terrain.pace));
    (void)sky_dispatch_step(&r->dispatch, &s->course, NULL, s->sample_us);
}

void sky_race_replay_init(sky_race_replay_t *r, const uint8_t order[4], uint32_t now_us)
{
    memset(r, 0, sizeof(*r));
    sky_pace_replay_init(&r->terrain, order, now_us);
    if (r->terrain.sim.failed || !sky_pace_layout(&r->terrain, 0, 0, 1, NEAR_X)) {
        sky_race_abort(r, SKY_RACE_SETUP);
        return;
    }
    r->turn_min_mm = 100000.0f;
}

/* 第一次稳定触地后载入直线、绕桶半圆及出弯直线，V0.17 根据融合位置闭环跟踪。 */
static uint8_t recovery_route(sky_pace_replay_t *t)
{
    sky_route_point_t *p = t->path;
    p[0] = (sky_route_point_t){FAR_X, 0, SKY_R_VIA};
    for (unsigned j = 0u; j <= 16u; ++j) {
        float angle = j * (3.14159265f / 16.0f);
        p[j + 1u] = (sky_route_point_t){
            TURN_X + (int32_t)(RADIUS * sinf(angle)),
            (int32_t)(RADIUS * (cosf(angle) - 1.0f)), SKY_R_VIA
        };
    }
    p[18] = (sky_route_point_t){TURN_X - 6000, BACK_Y, SKY_R_VIA};
    return sky_route_init_local(&t->sim.route, p, 19u, 0u);
}

static uint8_t return_route(sky_pace_replay_t *t)
{
    t->path[0] = (sky_route_point_t){TURN_X, BACK_Y, SKY_R_VIA};
    t->path[1] = (sky_route_point_t){FAR_X, BACK_Y, SKY_R_VIA};
    return sky_route_init_local(&t->sim.route, t->path, 2u, 1u);
}

/* 无动力示意段：水平速度每 5 ms 降 4 mm/s，3 s 后触地。高度只用于报告。
 * 独立用车模越过远边界的距离判断是否跨完，不能靠飞行计时签发 CLEAR。 */
static void model(sky_race_replay_t *r)
{
    sky_track_replay_t *s = &r->terrain.sim;
    const sky_dispatch_output_t *out = &r->dispatch.out;
    if (s->course.phase == SKY_C_GLIDE || s->course.phase == SKY_C_OVER) {
        float k = (float)++r->air_ticks / AIR_TICKS;
        r->height_mm = (int32_t)(2000.0f * k * (1.0f - k));
        sky_track_model_step(s, s->speed_mm_s - 4, 0u);
    } else {
        /* 预热沿用 V0.17 直行。触地至重新定位前仅惯性滑行。 */
        sky_track_model_step(s, out->drive ? out->target_mm_s : s->speed_mm_s, 1u);
    }
}

static sky_race_fault_t follow(sky_pace_replay_t *t)
{
    sky_track_replay_t *s = &t->sim;
    if (sky_route_update(&s->route, &s->course, &s->ground.fused, s->sample_us) != SKY_R_OK) {
        return SKY_RACE_ROUTE;
    }
    if (s->index % 2u == 0u && sky_track_update(&s->track, &s->route, &s->course,
        &s->ground.fused, s->sample_us) != SKY_TRACK_OK) { return SKY_RACE_TRACK; }
    if ((s->course.phase == SKY_C_CRUISE || s->course.phase == SKY_C_ELEMENT) &&
        !sky_pace_scene_step(t)) { return SKY_RACE_SCENE; }
    return SKY_RACE_OK;
}

static void observe(sky_race_replay_t *r, uint8_t wing_ready)
{
    sky_pace_replay_t *t = &r->terrain;
    sky_track_replay_t *s = &t->sim;
    const sky_fused_state_t *f = &s->ground.fused;
    sky_course_phase_t phase = s->course.phase;
    uint8_t leg = s->course.leg;
    int32_t left = leg ? f->x_mm - FAR_X : NEAR_X - f->x_mm;
    int32_t lateral = f->y_mm - (leg ? BACK_Y : 0);
    int32_t yaw = f->heading_mrad - (leg ? 4712 : 1571);
    sky_dispatch_input_t *i = &r->input;
    *i = (sky_dispatch_input_t){
        .t_us = s->sample_us, .leg = leg, .contact = 1u,
        .ground_ref_mm_s = t->pace.ref.v_mm_s,
        .wing_ready = wing_ready,
        .available_mm = left > 0 ? (uint32_t)left : 0u, .required_mm = 11000u
    };
    i->aligned = yaw > -60 && yaw < 60 && lateral > -150 && lateral < 150;
    switch (phase) {
    case SKY_C_CRUISE:
        i->prepare = !leg && s->course.count == 2u && s->route.fix.has_entry &&
                     s->route.fix.remaining_mm <= 14000 && t->pace.phase == SKY_PACE_CRUISE;
        i->finish = leg && s->course.count == 4u && s->x_mm <= 0.0f &&
                    fabsf(s->y_mm - BACK_Y) < 150.0f && t->pace.phase == SKY_PACE_CRUISE;
        break;
    case SKY_C_RUNUP:
        /* 在跟踪器进入终点区前关闭模拟起飞窗口，未到位由调度器拒绝。
         * 200 mm 仅为回放判定边界，不代表实车制动距离。 */
        i->launch_window = left <= 1000 && left > 200;
        /* 仅模拟许可，融合地速不能替代实车空速。 */
        i->launch_ok = i->aligned && f->v_mm_s >= 3950 && f->v_mm_s <= 4100;
        if (r->requested == SKY_WING_LAUNCH && i->wing_ready && i->launch_ok && i->launch_window) {
            i->airborne = 1u;
            i->contact = 0u;
        }
        break;
    case SKY_C_GLIDE:
    case SKY_C_OVER:
        i->airborne = r->air_ticks < AIR_TICKS;
        i->contact = !i->airborne;
        i->cleared = leg ? s->x_mm < NEAR_X - 400 : s->x_mm > FAR_X + 400;
        break;
    case SKY_C_TOUCHDOWN:
        i->stable = sky_age_us(s->sample_us, r->dispatch.since_us) >= 300000u &&
                    s->ground.tracking && i->aligned && wing_ready;
        i->ground_ref_mm_s = f->v_mm_s;
        break;
    case SKY_C_RECOVER:
        i->slow = f->x_mm >= TURN_X - 6000;
        break;
    case SKY_C_TURN:
        i->turned = r->passed_far && f->x_mm <= TURN_X - 2000 &&
                    f->y_mm < BACK_Y + 150 && f->heading_mrad > 4600 && f->heading_mrad < 4825;
        break;
    default: break;
    }
}

sky_race_fault_t sky_race_step(sky_race_replay_t *r, uint8_t wing_ready)
{
    sky_pace_replay_t *t = &r->terrain;
    sky_track_replay_t *s = &t->sim;
    sky_course_phase_t before = s->course.phase;
    if (s->index >= 30000u) { return SKY_RACE_TIMEOUT; }
    model(r);
    if (s->index < 400u) { return SKY_RACE_OK; }
    if (before != SKY_C_GLIDE && before != SKY_C_OVER && before != SKY_C_TOUCHDOWN) {
        sky_race_fault_t fault = follow(t);
        if (fault != SKY_RACE_OK) { return fault; }
    }
    if (before == SKY_C_TURN) {
        float dx = s->x_mm - TURN_X, dy = s->y_mm + RADIUS;
        float distance = sqrtf(dx * dx + dy * dy);
        if (distance < r->turn_min_mm) { r->turn_min_mm = distance; }
        /* 车翼外接圆、模拟大桶及采样余量的保守合计。 */
        if (distance < 1500.0f) { return SKY_RACE_TURN; }
        if (dx > 1800.0f && fabsf(dy) < 100.0f) { r->passed_far = 1u; }
    }
    observe(r, wing_ready);
    if (!sky_dispatch_step(&r->dispatch, &s->course, &r->input, s->sample_us)) {
        return SKY_RACE_DISPATCH;
    }
    if (r->requested != r->dispatch.out.wing) {
        r->requested = r->dispatch.out.wing;
        r->wing_us = s->sample_us;
    }
    if (!r->dispatch.out.track) { s->track = (sky_track_t){0}; }
    sky_course_phase_t after = s->course.phase;
    if (before == after) { return SKY_RACE_OK; }
    if (after == SKY_C_APPROACH) { memset(&t->pace, 0, sizeof(t->pace)); }
    if (after == SKY_C_RUNUP) { r->runup_mm[s->course.leg] = r->input.available_mm; }
    if (after == SKY_C_GLIDE) {
        r->air_ticks = 0u;
        sky_ground_input_t off = { .grounded = 0u };
        sky_ground_update(&s->ground, &off, s->sample_us);
        s->route.fix.valid = 0u;
    }
    if (after == SKY_C_RECOVER && !recovery_route(t)) { return SKY_RACE_ROUTE; }
    if (after == SKY_C_ALIGN && !return_route(t)) { return SKY_RACE_ROUTE; }
    if (before == SKY_C_TOUCHDOWN && after == SKY_C_CRUISE) {
        /* 返程越野地图从飞跃区出口前 1 m 起算，标记为本方向已通过的边界。 */
        if (!sky_pace_layout(t, NEAR_X + 1000, BACK_Y, -1, NEAR_X + 3000)) { return SKY_RACE_ROUTE; }
        /* 已有独立的跨区和稳定触地证据。从出口后的线段开始，还须通过横偏与 5 m 步长检查。 */
        s->route.segment = s->route.marks[0];
        s->route.along_mm = s->route.distance_mm[s->route.segment];
        t->pace.ref.v_mm_s = r->input.ground_ref_mm_s;
    }
    if (after == SKY_C_FINISHED) {
        s->done = 1u;
        memset(&t->pace, 0, sizeof(t->pace));
    }
    return SKY_RACE_OK;
}

static void field(sky_track_replay_t *s, const char *name, int32_t value)
{
    sky_replay_field(s->line, sizeof(s->line), &s->remaining, name, value);
}

static void report(sky_race_replay_t *r)
{
    sky_track_replay_t *s = &r->terrain.sim;
    if (s->remaining) { ++s->dropped; return; }
    if (s->done) {
        s->pending = s->failed ? "RACE V0.20 REPLAY FAIL\r\n" : "RACE V0.20 REPLAY FINISH\r\n";
        s->remaining = (uint16_t)strlen(s->pending);
        return;
    }
    field(s, "RACE ms=", (int32_t)s->index * 5);
    field(s, " leg=", s->course.leg);
    field(s, " phase=", s->course.phase);
    field(s, " count=", s->course.count);
    field(s, " flight=", s->course.flight_mask);
    field(s, " wing=", r->dispatch.out.wing);
    field(s, " drive=", r->dispatch.out.drive);
    field(s, " v=", s->speed_mm_s);
    s->line[s->remaining++] = '\r';
    s->line[s->remaining++] = '\n';
    s->pending = s->line;
}

void sky_race_replay_poll(sky_race_replay_t *r, uint32_t now_us)
{
    sky_track_replay_t *s = &r->terrain.sim;
    if (sky_periodic_take(&s->base_us, now_us, s->done ? 1000000u : 5000u)) {
        sky_course_phase_t old = s->course.phase;
        if (!s->done) {
            /* 模式 6 保留 V0.20 的固定延时基线。模式 7 由舵机反馈确认。 */
            uint8_t ready = sky_age_us(s->sample_us + 5000u, r->wing_us) >= 100000u;
            sky_race_fault_t fault = sky_race_step(r, ready);
            if (fault != SKY_RACE_OK) { sky_race_abort(r, fault); }
        }
        if (s->uart_ready && (s->done || old != s->course.phase || s->index % 200u == 0u)) { report(r); }
    }
    if (s->remaining) {
        uint16_t n = sky_uart_try_write(s->pending, s->remaining);
        s->pending += n;
        s->remaining -= n;
    }
}
