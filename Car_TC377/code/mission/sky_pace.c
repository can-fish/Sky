#include "code/mission/sky_pace.h"
#include "code/common/sky_stamp.h"

/* 下标沿用 SKY_ELEMENT_*。均为仿真假设，不是路测标定。 */
static const int32_t speed[] = { SKY_PACE_CRUISE_MM_S, 2600, 1300, 2200, 1600 };

static int known(uint8_t e)
{
    return e >= SKY_ELEMENT_RAMP && e <= SKY_ELEMENT_CONES;
}

static void forget(sky_pace_t *p)
{
    p->candidate = p->votes = p->element = p->late = 0u;
    p->lead_mm = 0;
}

static void observe(sky_pace_t *p, const sky_vision_obs_t *o, uint8_t completed, uint32_t now)
{
    if (!sky_fresh_ms(now, p->capture_us, SKY_AGE_VISION_MS)) { forget(p); }
    if (!o || !sky_fresh_ms(now, o->t_capture_us, SKY_AGE_VISION_MS)) { return; }
    if (p->seen_obs && (o->seq == p->obs_seq || o->seq - p->obs_seq >= 0x80000000u ||
        o->t_capture_us == p->capture_us || sky_age_us(o->t_capture_us, p->capture_us) >= 0x80000000u)) {
        return;
    }
    p->seen_obs = 1u;
    p->obs_seq = o->seq;
    p->capture_us = o->t_capture_us;
    if (o->valid != 1u || o->quality < 70u || o->quality > 100u || !known(o->element) ||
        (completed & (1u << (o->element - 1u)))) {
        forget(p);
        return;
    }
    if (o->element != p->candidate) {
        forget(p);
        p->candidate = o->element;
    }
    if (p->votes < 3u) { ++p->votes; }
    if (p->votes == 3u) { p->element = p->candidate; }
}

static int valid(const sky_course_t *c, const sky_route_t *r, const sky_fused_state_t *f, uint32_t now)
{
    const unsigned need = SKY_VALID_POS | SKY_VALID_SPEED;
    if (!c || !r || !f || !r->points || !r->fix.valid || r->fix.result != SKY_R_OK ||
        c->leg != r->leg || r->last_seq != f->seq || r->last_us != f->t_us ||
        !sky_fresh_ms(now, f->t_us, SKY_AGE_CONTROL_MS) || (f->valid_mask & need) != need ||
        f->v_mm_s < 0 || f->v_mm_s > 10000) { return 0; }
    if (c->phase == SKY_C_ELEMENT) {
        return known(c->element) && !(c->completed_mask & (1u << (c->element - 1u)));
    }
    if (c->phase != SKY_C_CRUISE) { return 0; }
    if (c->count == 2u * (c->leg + 1u)) { return 1; } /* 只剩飞跃入口或终点 */
    uint8_t i = r->fix.entry_index;
    return r->fix.has_entry && i < r->count && r->points[i].mark == SKY_R_ENTRY &&
           r->fix.remaining_mm >= -300;
}

/* 匀加减速里程向上取整，另留 200 ms 和 400 mm 的响应、定位余量。 */
static int32_t distance_mm(int32_t v, int32_t target)
{
    int32_t delta = v * v - target * target;
    const int32_t twice_accel = 2 * 50 * SKY_PACE_STEP_MM_S;
    return ((delta < 0 ? -delta : delta) + twice_accel - 1) / twice_accel;
}

static void approach(sky_pace_t *p, int32_t v, int32_t remaining, int32_t previous)
{
    int32_t target = speed[p->element ? p->element : SKY_ELEMENT_BUMP];
    if (p->element && p->phase == SKY_PACE_APPROACH) {
        return; /* 临近入口时，车速变化不重新打开门限 */
    }
    int32_t run = distance_mm(v, target);
    p->lead_mm = run + (v > target ? v : target) / 5 + 400;
    if (remaining > p->lead_mm && !(p->phase == SKY_PACE_CAUTION && !p->element)) {
        if (p->phase != SKY_PACE_RECOVER) { p->phase = SKY_PACE_CRUISE; }
        p->goal_mm_s = SKY_PACE_CRUISE_MM_S;
    } else if (!p->element) {
        p->phase = SKY_PACE_CAUTION;
        p->goal_mm_s = v < target ? v : target;
    } else {
        p->phase = SKY_PACE_APPROACH;
        p->late = remaining < run;
        p->goal_mm_s = p->late && target > v ? (v < previous ? v : previous) : target;
    }
}

void sky_pace_update(sky_pace_t *p, const sky_course_t *c, const sky_route_t *r,
                     const sky_fused_state_t *f, const sky_vision_obs_t *obs, uint32_t now)
{
    int32_t previous = p->ref.v_mm_s;
    p->ref = (sky_motion_ref_t){ .seq = p->ref.seq + 1u,
                                .t_deadline_us = now + SKY_AGE_DECISION_MS * 1000u };
    if (!valid(c, r, f, now) || (p->phase == SKY_PACE_HOLD &&
        (c->phase == SKY_C_ELEMENT ? c->element != p->element :
         c->count != p->count + 1u || !(c->completed_mask & (1u << (p->element - 1u)))))) {
        forget(p);
        p->phase = SKY_PACE_STOP;
        p->goal_mm_s = 0;
        return;
    }
    int32_t v = f->v_mm_s;
    if (p->phase == SKY_PACE_STOP) { previous = v; }
    if (c->phase == SKY_C_ELEMENT) {
        /* 入口事件比视觉预告优先。此时路线可以已指向下一项甚至飞跃区。 */
        if (p->phase != SKY_PACE_HOLD) {
            /* 入口才知道类别、预测不符或调速距离不足时，区内也不补做冲刺。 */
            uint8_t late = p->late || p->phase != SKY_PACE_APPROACH || p->element != c->element;
            forget(p);
            p->phase = SKY_PACE_HOLD;
            p->element = c->element;
            p->late = late;
            p->goal_mm_s = speed[c->element];
            if (late && p->goal_mm_s > previous) { p->goal_mm_s = previous; }
        }
    } else {
        uint8_t entry = c->count < 2u * (c->leg + 1u) ? r->fix.entry_index : 0u;
        if (p->phase == SKY_PACE_STOP || p->phase == SKY_PACE_HOLD ||
            p->entry_index != entry || p->leg != c->leg) {
            forget(p);
            p->phase = p->phase == SKY_PACE_HOLD ? SKY_PACE_RECOVER : SKY_PACE_CRUISE;
            p->entry_index = entry;
        }
        if (p->phase != SKY_PACE_APPROACH) { p->goal_mm_s = SKY_PACE_CRUISE_MM_S; }
        if (p->phase == SKY_PACE_RECOVER && previous == SKY_PACE_CRUISE_MM_S) {
            p->phase = SKY_PACE_CRUISE;
        }
        if (entry) {
            observe(p, obs, c->completed_mask, now);
            approach(p, v, r->fix.remaining_mm, previous);
        }
    }
    p->leg = c->leg;
    p->count = c->count;
    p->ref.mode = p->phase == SKY_PACE_CAUTION ? SKY_MOTION_DEGRADED :
                  p->phase == SKY_PACE_HOLD || p->phase == SKY_PACE_APPROACH ?
                  SKY_MOTION_ELEMENT : SKY_MOTION_CRUISE;
    int32_t dv = p->goal_mm_s - previous;
    if (dv > SKY_PACE_STEP_MM_S) { dv = SKY_PACE_STEP_MM_S; }
    if (dv < -SKY_PACE_STEP_MM_S) { dv = -SKY_PACE_STEP_MM_S; }
    p->ref.v_mm_s = previous + dv;
}
