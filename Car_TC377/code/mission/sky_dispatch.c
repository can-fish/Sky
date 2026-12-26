#include "code/mission/sky_dispatch.h"
#include "code/common/sky_stamp.h"

static uint8_t send(sky_course_t *c, sky_course_kind_t kind, const sky_dispatch_input_t *in, uint32_t now)
{
    sky_course_event_t e = {
        .kind = kind, .leg = c->leg, .confirmed = 1u, .seq = c->last_seq + 1u, .t_us = now,
        .available_mm = in->available_mm, .required_mm = in->required_mm
    };
    return sky_course_apply(c, &e, now) == SKY_C_OK;
}

static uint8_t stop(sky_dispatch_t *d, sky_course_t *c, uint32_t now)
{
    sky_course_event_t e = { .kind = SKY_E_STOP };
    if (c->phase != SKY_C_STOPPED) {
        sky_course_result_t reason = c->result;
        (void)sky_course_apply(c, &e, now);
        c->result = reason;
    }
    d->out = (sky_dispatch_output_t){0};
    d->phase = c->phase;
    d->launched = 0u;
    return 0u;
}

/* 每帧最多提交一个事件，禁止把同一帧的离地、越界、触地证据连续消费。 */
static uint8_t advance(sky_dispatch_t *d, sky_course_t *c, const sky_dispatch_input_t *i, uint32_t now)
{
    uint8_t bit = (uint8_t)(1u << c->leg);
    uint32_t age = sky_age_us(now, d->since_us);
    switch (c->phase) {
    case SKY_C_CRUISE:
        if (i->finish) {
            return d->stable_mask == 3u && c->flight_mask == 3u && send(c, SKY_E_FINISH, i, now);
        }
        return !i->prepare || send(c, SKY_E_PREPARE, i, now);
    case SKY_C_ELEMENT:
        return 1u;
    case SKY_C_APPROACH:
        if (age > 3000000u) { return 0u; }
        if (!i->aligned || !i->wing_ready) { return 1u; }
        return send(c, SKY_E_RUNUP, i, now);
    case SKY_C_RUNUP:
        if (age > 10000000u || !i->aligned) { return 0u; }
        if (i->airborne) {
            if (!d->launched || !i->wing_ready || !i->launch_ok || !i->launch_window ||
                !send(c, SKY_E_LIFTOFF, i, now)) { return 0u; }
            d->launched = 0u;
            d->launch_mask |= bit;
        } else if (i->launch_window) {
            if (!i->launch_ok) { return 0u; }
            d->launched = 1u;
        } else if (d->launched) { return 0u; }
        return 1u;
    case SKY_C_GLIDE:
        if (i->contact) { return send(c, SKY_E_TOUCH, i, now); } /* V0.14 提前触地锁止 */
        if (!i->airborne || age > 5000000u) { return 0u; }
        if (i->cleared) {
            if (!send(c, SKY_E_CLEAR, i, now)) { return 0u; }
            d->clear_mask |= bit;
        }
        return 1u;
    case SKY_C_OVER:
        if (age > 3000000u) { return 0u; }
        return i->contact ? send(c, SKY_E_TOUCH, i, now) : i->airborne;
    case SKY_C_TOUCHDOWN:
        if (age > 3000000u) { return 0u; }
        if (!i->contact) { return i->airborne && send(c, SKY_E_BOUNCE, i, now); }
        if (i->stable) {
            if (!(d->launch_mask & d->clear_mask & bit) || !send(c, SKY_E_STABLE, i, now)) { return 0u; }
            d->stable_mask |= bit;
        }
        return 1u;
    case SKY_C_RECOVER:
        return age <= 10000000u && (!i->slow || send(c, SKY_E_SLOW, i, now));
    case SKY_C_TURN:
        return age <= 16000000u && (!i->turned || send(c, SKY_E_TURN, i, now));
    case SKY_C_ALIGN:
        return age <= 3000000u && (!i->aligned || send(c, SKY_E_ALIGN, i, now));
    default:
        return 0u;
    }
}

uint8_t sky_dispatch_step(sky_dispatch_t *d, sky_course_t *c, const sky_dispatch_input_t *i,
                          uint32_t now)
{
    d->out = (sky_dispatch_output_t){0};
    if (c->phase == SKY_C_FINISHED) { return 1u; }
    if (!i || i->leg != c->leg || c->leg > 1u || !sky_fresh_ms(now, i->t_us, SKY_AGE_CONTROL_MS) ||
        (i->contact && i->airborne) || (!i->contact && c->phase != SKY_C_GLIDE &&
         c->phase != SKY_C_OVER && c->phase != SKY_C_TOUCHDOWN &&
         !(c->phase == SKY_C_RUNUP && i->airborne))) { return stop(d, c, now); }
    if (d->phase != c->phase) { d->since_us = now; }
    if (!advance(d, c, i, now)) { return stop(d, c, now); }
    if (d->phase != c->phase) { d->since_us = now; }
    d->phase = c->phase;
    sky_dispatch_output_t *o = &d->out;
    if (c->phase == SKY_C_FINISHED) { return 1u; }
    if (c->phase == SKY_C_GLIDE || c->phase == SKY_C_OVER || c->phase == SKY_C_TOUCHDOWN) {
        o->wing = SKY_WING_GLIDE;
        return 1u;
    }
    o->drive = o->track = 1u;
    o->wing = SKY_WING_GROUND;
    switch (c->phase) {
    case SKY_C_APPROACH:
    case SKY_C_RUNUP:
        o->wing = d->launched ? SKY_WING_LAUNCH : SKY_WING_RUNUP;
        o->target_mm_s = c->phase == SKY_C_RUNUP ? 4000 : 1800;
        break;
    case SKY_C_RECOVER: o->target_mm_s = 2600; break;
    case SKY_C_TURN:
    case SKY_C_ALIGN: o->target_mm_s = 1500; break;
    default:
        if (i->ground_ref_mm_s <= 0) { return stop(d, c, now); }
        o->target_mm_s = i->ground_ref_mm_s;
        break;
    }
    return 1u;
}
