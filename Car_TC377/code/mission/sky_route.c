#include "code/mission/sky_route.h"
#include "code/common/sky_stamp.h"
#include <math.h>

static int in_field(int32_t x, int32_t y)
{
    return x >= -SKY_ROUTE_LIMIT_MM && x <= SKY_ROUTE_LIMIT_MM &&
           y >= -SKY_ROUTE_LIMIT_MM && y <= SKY_ROUTE_LIMIT_MM;
}

static int64_t norm2(int32_t x, int32_t y)
{
    return (int64_t)x * x + (int64_t)y * y;
}

static uint8_t init_route(sky_route_t *r, const sky_route_point_t *p, uint8_t n, uint8_t leg,
                          uint8_t local)
{
    uint8_t used = 0u;
    *r = (sky_route_t){0};
    r->fix.result = SKY_R_BAD_MAP;
    if (!p || n < (local ? 2u : 4u) || n > SKY_ROUTE_MAX_POINTS || leg > 1u || p[0].mark != SKY_R_VIA) {
        return 0u;
    }
    for (uint8_t i = 0u; i < n; ++i) {
        if (!in_field(p[i].x_mm, p[i].y_mm)) { return 0u; }
        if (p[i].mark != SKY_R_VIA) {
            sky_route_mark_t expected = used == (leg ? 0u : 2u) ? SKY_R_FLIGHT : SKY_R_ENTRY;
            if (local || used >= 3u || p[i].mark != expected) { return 0u; }
            r->marks[used++] = i;
        }
        if (i) {
            int32_t dx = p[i].x_mm - p[i - 1u].x_mm;
            int32_t dy = p[i].y_mm - p[i - 1u].y_mm;
            if (!dx && !dy) { return 0u; }
            uint32_t length = (uint32_t)(sqrtf((float)norm2(dx, dy)) + 0.5f);
            r->distance_mm[i] = r->distance_mm[i - 1u] + length;
        }
    }
    if (!local && used != 3u) { return 0u; }
    r->points = p;
    r->count = n;
    r->leg = leg;
    r->fix.result = SKY_R_NO_POS;
    return 1u;
}

uint8_t sky_route_init(sky_route_t *r, const sky_route_point_t *p, uint8_t n, uint8_t leg)
{
    return init_route(r, p, n, leg, 0u);
}

uint8_t sky_route_init_local(sky_route_t *r, const sky_route_point_t *p, uint8_t n, uint8_t leg)
{
    return init_route(r, p, n, leg, 1u);
}

/* 只按已确认的赛程选择入口。进入项目后预告下一项，跨区后不再报本方向飞跃入口。 */
static uint8_t next_mark(const sky_course_t *c)
{
    switch (c->phase) {
    case SKY_C_CRUISE:
    case SKY_C_ELEMENT:
        return (uint8_t)(c->count - c->leg + (c->phase == SKY_C_ELEMENT));
    case SKY_C_ALIGN:
    case SKY_C_APPROACH:
    case SKY_C_RUNUP:
        return c->leg ? 0u : 2u;
    default:
        return 3u;
    }
}

typedef struct {
    float error2;
    uint32_t along;
    int32_t lateral;
    uint8_t segment;
} projection_t;

/* 选段用到有限线段的距离，横向偏差则保留相对行进方向的符号。
 * 先用整数做点积和叉积，避免长直线上相近大浮点数相减丢失毫米级偏差。 */
static projection_t project(const sky_route_t *r, uint8_t i, const sky_fused_state_t *p)
{
    const sky_route_point_t *a = &r->points[i], *b = a + 1;
    int32_t dx = b->x_mm - a->x_mm, dy = b->y_mm - a->y_mm;
    int32_t x = p->x_mm - a->x_mm, y = p->y_mm - a->y_mm;
    int64_t length2 = norm2(dx, dy);
    int64_t dot = (int64_t)x * dx + (int64_t)y * dy;
    float length = sqrtf((float)length2);
    float side = (float)((int64_t)x * dy - (int64_t)y * dx) / length;
    projection_t q;
    q.segment = i;
    q.lateral = (int32_t)(side + (side < 0.0f ? -0.5f : 0.5f));
    if (dot <= 0) {
        q.error2 = (float)norm2(x, y);
        q.along = r->distance_mm[i];
    } else if (dot >= length2) {
        q.error2 = (float)norm2(x - dx, y - dy);
        q.along = r->distance_mm[i + 1u];
    } else {
        q.error2 = side * side;
        q.along = r->distance_mm[i] + (uint32_t)((float)dot / length + 0.5f);
        if (q.along > r->distance_mm[i + 1u]) { q.along = r->distance_mm[i + 1u]; }
    }
    return q;
}

sky_route_result_t sky_route_update(sky_route_t *r, const sky_course_t *c,
                                    const sky_fused_state_t *p, uint32_t now_us)
{
    sky_route_fix_t *f = &r->fix;
    *f = (sky_route_fix_t){0};
    if (!r->points) { return f->result = SKY_R_BAD_MAP; }
    if (c->leg != r->leg) { return f->result = SKY_R_WRONG_LEG; }
    if (c->phase <= SKY_C_OFF || c->phase >= SKY_C_FINISHED ||
        c->count < 2u * c->leg || c->count > 2u * (c->leg + 1u)) {
        return f->result = SKY_R_INACTIVE;
    }
    if (!p || !(p->valid_mask & SKY_VALID_POS) || !in_field(p->x_mm, p->y_mm)) {
        return f->result = SKY_R_NO_POS;
    }
    if (r->seen && (p->seq == r->last_seq || p->seq - r->last_seq >= 0x80000000u)) {
        return f->result = SKY_R_DUPLICATE;
    }
    if (!sky_fresh_ms(now_us, p->t_us, SKY_AGE_CONTROL_MS) ||
        (r->seen && sky_age_us(p->t_us, r->last_us) >= 0x80000000u)) {
        return f->result = SKY_R_STALE;
    }

    projection_t best = project(r, r->segment, p);
    if (r->seen && r->segment + 2u < r->count) {
        projection_t next = project(r, (uint8_t)(r->segment + 1u), p);
        if (next.error2 < best.error2) { best = next; }
    }
    if (best.error2 > (float)(SKY_ROUTE_WIDTH_MM * SKY_ROUTE_WIDTH_MM)) {
        return f->result = SKY_R_OFF_PATH;
    }
    uint32_t step = best.along > r->along_mm ? best.along - r->along_mm : r->along_mm - best.along;
    if (step > SKY_ROUTE_STEP_MM) { return f->result = SKY_R_JUMP; }

    r->seen = 1u;
    r->last_seq = p->seq;
    r->last_us = p->t_us;
    f->segment = r->segment = best.segment;
    f->along_mm = r->along_mm = best.along;
    f->lateral_mm = best.lateral;
    f->valid = 1u;
    uint8_t slot = next_mark(c);
    if (slot < 3u && r->marks[slot] != 0u) {
        f->has_entry = 1u;
        f->entry_index = r->marks[slot];
        f->remaining_mm = (int32_t)r->distance_mm[f->entry_index] - (int32_t)best.along;
    }
    return f->result = SKY_R_OK;
}
