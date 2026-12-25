#include "code/mission/sky_course.h"
#include "code/common/sky_stamp.h"

void sky_course_reset(sky_course_t *course)
{
    *course = (sky_course_t){0};
}

/* 只有越过出口才计入清单。锥桶事件描述已穿过的间隙，不能靠计时推断。 */
static sky_course_result_t enter(sky_course_t *c, const sky_course_event_t *e)
{
    if (e->element < SKY_ELEMENT_RAMP || e->element > SKY_ELEMENT_CONES) {
        return SKY_C_INVALID;
    }
    if (c->completed_mask & (1u << (e->element - 1u))) { return SKY_C_REPEAT; }
    if (c->count >= (c->leg ? 4u : 2u)) { return SKY_C_ORDER; }
    if (e->element == SKY_ELEMENT_CONES && !e->gaps) { return SKY_C_GAP_ERROR; }
    c->element = e->element;
    c->gaps = e->element == SKY_ELEMENT_CONES ? e->gaps : 0u;
    c->passed = 0u;
    c->last_side = 0;
    c->phase = SKY_C_ELEMENT;
    return SKY_C_OK;
}

static sky_course_result_t cross_gap(sky_course_t *c, const sky_course_event_t *e)
{
    if (c->element != SKY_ELEMENT_CONES || e->element != c->element ||
        e->gap != c->passed + 1u || e->gap > c->gaps ||
        (e->side != 1 && e->side != -1) || e->side == c->last_side) {
        return SKY_C_GAP_ERROR;
    }
    c->passed = e->gap;
    c->last_side = e->side;
    return SKY_C_OK;
}

static void complete_leg(sky_course_t *c, uint8_t flew)
{
    uint8_t bit = (uint8_t)(1u << c->leg);
    if (flew) { c->flight_mask |= bit; }
    else { c->bypass_mask |= bit; }
    c->phase = c->leg ? SKY_C_CRUISE : SKY_C_RECOVER;
}

static sky_course_result_t advance(sky_course_t *c, const sky_course_event_t *e)
{
    if (e->leg != c->leg) { return SKY_C_WRONG_LEG; }
    switch (c->phase) {
    case SKY_C_OFF:
        if (e->kind != SKY_E_START) { return SKY_C_ORDER; }
        c->phase = SKY_C_CRUISE;
        break;
    case SKY_C_CRUISE:
        if (e->kind == SKY_E_ENTER) { return enter(c, e); }
        if (e->kind == SKY_E_PREPARE && !c->leg && c->count == 2u) {
            c->phase = SKY_C_APPROACH;
        } else if (e->kind == SKY_E_FINISH && c->leg && c->completed_mask == 0x0fu &&
                   (c->flight_mask | c->bypass_mask) == 3u) {
            c->phase = SKY_C_FINISHED;
        } else { return SKY_C_ORDER; }
        break;
    case SKY_C_ELEMENT:
        if (e->kind == SKY_E_GAP) { return cross_gap(c, e); }
        if (e->kind != SKY_E_EXIT || e->element != c->element) { return SKY_C_ORDER; }
        if (c->passed != c->gaps) { return SKY_C_GAP_ERROR; }
        c->completed_mask |= (uint8_t)(1u << (c->element - 1u));
        ++c->count;
        c->element = SKY_ELEMENT_NONE;
        c->phase = SKY_C_CRUISE;
        break;
    case SKY_C_APPROACH:
        if (e->kind == SKY_E_BYPASS) {
            complete_leg(c, 0u);
        } else if (e->kind == SKY_E_RUNUP) {
            /* 每个方向均须有本次量距，禁止继承去程余量。 */
            if (!e->required_mm || e->available_mm < e->required_mm) { return SKY_C_SHORT; }
            c->phase = SKY_C_RUNUP;
        } else { return SKY_C_ORDER; }
        break;
    case SKY_C_RUNUP:
        if (e->kind != SKY_E_LIFTOFF) { return SKY_C_ORDER; }
        c->phase = SKY_C_GLIDE;
        break;
    case SKY_C_GLIDE:
        if (e->kind == SKY_E_TOUCH) {
            c->phase = SKY_C_STOPPED;
            return SKY_C_EARLY_TOUCH;
        }
        if (e->kind != SKY_E_CLEAR) { return SKY_C_ORDER; }
        c->phase = SKY_C_OVER;
        break;
    case SKY_C_OVER:
        if (e->kind != SKY_E_TOUCH) { return SKY_C_ORDER; }
        c->phase = SKY_C_TOUCHDOWN;
        break;
    case SKY_C_TOUCHDOWN:
        if (e->kind == SKY_E_BOUNCE) { c->phase = SKY_C_OVER; }
        else if (e->kind == SKY_E_STABLE) { complete_leg(c, 1u); }
        else { return SKY_C_ORDER; }
        break;
    case SKY_C_RECOVER:
        if (e->kind != SKY_E_SLOW) { return SKY_C_ORDER; }
        c->phase = SKY_C_TURN;
        break;
    case SKY_C_TURN:
        if (e->kind != SKY_E_TURN) { return SKY_C_ORDER; }
        c->leg = 1u;
        c->phase = SKY_C_ALIGN;
        break;
    case SKY_C_ALIGN:
        if (e->kind != SKY_E_ALIGN) { return SKY_C_ORDER; }
        c->phase = SKY_C_APPROACH;
        break;
    default:
        return SKY_C_ORDER;
    }
    return SKY_C_OK;
}

sky_course_result_t sky_course_apply(sky_course_t *c, const sky_course_event_t *e, uint32_t now_us)
{
    /* STOP 不依赖感知质量、方向或消息新鲜度，不允许后续 START 自动重启。 */
    if (e->kind == SKY_E_STOP) {
        if (c->phase != SKY_C_FINISHED) { c->phase = SKY_C_STOPPED; }
        return c->result = SKY_C_OK;
    }
    if (c->seen && (e->seq == c->last_seq || e->seq - c->last_seq >= 0x80000000u)) {
        return c->result = SKY_C_DUPLICATE;
    }
    c->seen = 1u;
    c->last_seq = e->seq;
    if (!sky_fresh_ms(now_us, e->t_us, SKY_AGE_VISION_MS) ||
        (c->has_time && sky_age_us(e->t_us, c->last_us) >= 0x80000000u)) {
        return c->result = SKY_C_STALE;
    }
    c->last_us = e->t_us;
    c->has_time = 1u;
    if (e->confirmed != 1u || (unsigned)e->kind > SKY_E_STOP) {
        return c->result = SKY_C_INVALID;
    }
    return c->result = advance(c, e);
}
