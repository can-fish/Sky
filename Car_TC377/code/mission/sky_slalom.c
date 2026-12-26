#include "code/mission/sky_slalom.h"
#include <math.h>
#include <float.h>

#define STRAIGHT_MM 1500.0f
#define TRANSITION_MM 3000.0f
#if 3 + 4 * (SKY_SLALOM_MAX + 1) > SKY_ROUTE_MAX_POINTS
#error "Not enough route points for slalom"
#endif

typedef struct { float x, y; } axis_t;

static float norm(float x, float y)
{
    return sqrtf(x * x + y * y);
}

static float station(sky_xy_t p, sky_xy_t base, axis_t u)
{
    return (float)(p.x - base.x) * u.x + (float)(p.y - base.y) * u.y;
}

static int32_t mm(float v)
{
    return (int32_t)(v + (v < 0.0f ? -0.5f : 0.5f));
}

static int inside(sky_xy_t p)
{
    return p.x >= -SKY_ROUTE_LIMIT_MM && p.x <= SKY_ROUTE_LIMIT_MM &&
           p.y >= -SKY_ROUTE_LIMIT_MM && p.y <= SKY_ROUTE_LIMIT_MM;
}

static float envelope_radius(const sky_envelope_t *s)
{
    float body = norm((float)(s->front > s->rear ? s->front : s->rear), (float)s->half_width);
    float wing = norm((float)(s->wing_front > s->wing_rear ? s->wing_front : s->wing_rear),
                      (float)s->half_span);
    return wing > body ? wing : body;
}

static int shape_ok(const sky_envelope_t *s)
{
    return s->front > 0 && s->rear >= 0 && s->half_width > 0 && s->wing_front > 0 &&
           s->wing_rear >= 0 && s->half_span >= s->half_width && s->radius > 0 && s->margin >= 0;
}

/* 先对每条弦与所有锥桶做外接圆预检，不依赖车辆恰好沿切线行驶。 */
static int append(sky_slalom_plan_t *plan, const sky_slalom_map_t *m, sky_xy_t b, float limit)
{
    if (!inside(b)) { return 0; }
    if (plan->count) {
        const sky_route_point_t *a = &plan->points[plan->count - 1u];
        float dx = (float)(b.x - a->x_mm), dy = (float)(b.y - a->y_mm);
        float len2 = dx * dx + dy * dy;
        if (len2 < 1.0f) { return 0; }
        for (unsigned i = 0; i < m->count; ++i) {
            float x = (float)(m->cones[i].x - a->x_mm), y = (float)(m->cones[i].y - a->y_mm);
            float t = (dx * x + dy * y) / len2;
            if (t < 0.0f) { t = 0.0f; }
            if (t > 1.0f) { t = 1.0f; }
            x -= t * dx;
            y -= t * dy;
            if (x * x + y * y < limit * limit) { return 0; }
        }
    }
    plan->points[plan->count++] = (sky_route_point_t){ b.x, b.y, SKY_R_VIA };
    return 1;
}

/* 在出入口基线的纵横坐标下插值。各绕行极值横向速度为零，桶间中点落在间隙中心。 */
static int candidate(sky_slalom_plan_t *p, const sky_slalom_map_t *m, axis_t u,
                     float length, int side, float limit)
{
    axis_t right = { u.y, -u.x };
    p->count = 0u;
    p->first_side = (int8_t)side;
    float last_s = STRAIGHT_MM, last_d = 0.0f;
    sky_xy_t start = { m->entry.x + mm(u.x * last_s), m->entry.y + mm(u.y * last_s) };
    if (!append(p, m, m->entry, limit) || !append(p, m, start, limit)) { return 0; }
    for (unsigned i = 0; i <= m->count; ++i) {
        float s = length - STRAIGHT_MM, d = 0.0f;
        if (i < m->count) {
            s = station(m->cones[i], m->entry, u);
            d = station(m->cones[i], m->entry, right) + (float)(side * m->offset_mm);
            side = -side;
        }
        for (unsigned j = 1; j <= 4u; ++j) {
            float t = 0.25f * (float)j;
            float along = last_s + t * (s - last_s);
            float cross = last_d + t * t * (3.0f - 2.0f * t) * (d - last_d);
            sky_xy_t point = { m->entry.x + mm(u.x * along + right.x * cross),
                               m->entry.y + mm(u.y * along + right.y * cross) };
            if (!append(p, m, point, limit)) { return 0; }
        }
        last_s = s;
        last_d = d;
    }
    return append(p, m, m->exit, limit);
}

sky_slalom_result_t sky_slalom_plan(sky_slalom_plan_t *p, const sky_slalom_map_t *m)
{
    *p = (sky_slalom_plan_t){ .count = 0u };
    if (!m || m->count < 3u || m->count > SKY_SLALOM_MAX || !shape_ok(&m->shape) ||
        !inside(m->entry) || !inside(m->exit) || m->offset_mm <= 0 ||
        m->offset_mm > SKY_ROUTE_LIMIT_MM) { return SKY_SLALOM_BAD_MAP; }
    axis_t u = { (float)(m->exit.x - m->entry.x), (float)(m->exit.y - m->entry.y) };
    float length = norm(u.x, u.y);
    if (length == 0.0f) { return SKY_SLALOM_BAD_MAP; }
    u.x /= length;
    u.y /= length;
    axis_t right = { u.y, -u.x };
    float last = 0.0f;
    for (unsigned i = 0; i < m->count; ++i) {
        if (!inside(m->cones[i])) { return SKY_SLALOM_BAD_MAP; }
        float s = station(m->cones[i], m->entry, u);
        if (s <= last || s >= length) { return SKY_SLALOM_BAD_MAP; }
        if (s - last < TRANSITION_MM + (i ? 0.0f : STRAIGHT_MM)) { return SKY_SLALOM_TOO_TIGHT; }
        last = s;
    }
    if (length - last < TRANSITION_MM + STRAIGHT_MM) { return SKY_SLALOM_TOO_TIGHT; }
    float limit = envelope_radius(&m->shape) + (float)m->shape.radius + (float)m->shape.margin;
    /* 入口先选横移较小的一侧。若该侧预检不通过，尝试镜像绕法。 */
    int side = station(m->cones[0], m->entry, right) >= 0.0f ? -1 : 1;
    if (candidate(p, m, u, length, side, limit) || candidate(p, m, u, length, -side, limit)) {
        return SKY_SLALOM_OK;
    }
    p->count = 0u;
    return SKY_SLALOM_TOO_TIGHT;
}

static float outside(float value, float low, float high)
{
    return value < low ? low - value : value > high ? value - high : 0.0f;
}

static void reduce(sky_clearance_t *min, sky_clearance_t v)
{
    if (v.body < min->body) { min->body = v.body; }
    if (v.wing < min->wing) { min->wing = v.wing; }
    if (v.left_tip < min->left_tip) { min->left_tip = v.left_tip; }
    if (v.right_tip < min->right_tip) { min->right_tip = v.right_tip; }
}

sky_clearance_t sky_slalom_clearance(const sky_slalom_map_t *m, sky_pose_t p)
{
    const sky_envelope_t *s = &m->shape;
    float sn = sinf(p.yaw), cs = cosf(p.yaw);
    sky_clearance_t min = { FLT_MAX, FLT_MAX, FLT_MAX, FLT_MAX };
    for (unsigned i = 0; i < m->count; ++i) {
        float x = (float)m->cones[i].x - p.x, y = (float)m->cones[i].y - p.y;
        float f = x * sn + y * cs, r = x * cs - y * sn;
        float fore = outside(f, -(float)s->rear, (float)s->front);
        float chord = outside(f, -(float)s->wing_rear, (float)s->wing_front);
        float radius = (float)s->radius, span = (float)s->half_span;
        sky_clearance_t v = {
            norm(fore, outside(r, -(float)s->half_width, (float)s->half_width)) - radius,
            norm(chord, outside(r, -span, span)) - radius,
            norm(chord, r + span) - radius, norm(chord, r - span) - radius
        };
        reduce(&min, v);
    }
    return min;
}

/* 只认后轴轨迹与相邻桶心有限连线的交点。正方向为从线左侧穿到右侧。 */
static int crossing(sky_pose_t prev, sky_pose_t curr, sky_xy_t a, sky_xy_t b, int8_t *side)
{
    float dx = (float)(b.x - a.x), dy = (float)(b.y - a.y);
    float u = (prev.x - a.x) * dy - (prev.y - a.y) * dx;
    float v = (curr.x - a.x) * dy - (curr.y - a.y) * dx;
    if (v == 0.0f) { return 0; }
    int8_t old = *side;
    *side = v > 0.0f ? 1 : -1;
    if (!old || old == *side) { return 0; }
    float t = u / (u - v);
    float dot = (prev.x - a.x + t * (curr.x - prev.x)) * dx +
                (prev.y - a.y + t * (curr.y - prev.y)) * dy;
    return dot > 0.0f && dot < dx * dx + dy * dy ? (v > 0.0f ? 1 : -1) : 0;
}

sky_slalom_result_t sky_slalom_check(sky_slalom_check_t *c, const sky_slalom_map_t *m,
                                     const sky_slalom_plan_t *plan, sky_pose_t p)
{
    if (c->result != SKY_SLALOM_OK) { return c->result; }
    if (!plan->count || m->count < 3u || m->count > SKY_SLALOM_MAX) {
        return c->result = SKY_SLALOM_BAD_MAP;
    }
    sky_pose_t prev = c->seen ? c->previous : p;
    float dx = p.x - prev.x, dy = p.y - prev.y;
    float turn = p.yaw - prev.yaw;
    if (turn > 3.14159265f) { turn -= 6.28318531f; }
    else if (turn < -3.14159265f) { turn += 6.28318531f; }
    float step = norm(dx, dy);
    float ux = (float)(m->exit.x - m->entry.x), uy = (float)(m->exit.y - m->entry.y);
    if (!(step <= 100.0f && fabsf(turn) <= 0.2f) || dx * ux + dy * uy < -0.001f) {
        return c->result = SKY_SLALOM_WRONG_WAY;
    }
    c->current = sky_slalom_clearance(m, p);
    if (!c->seen) { c->minimum = c->current; }
    reduce(&c->minimum, c->current);
    /* 每步模型以中点航向平移，转角线性变化。整步运动上界同时覆盖两帧间的扫掠。 */
    float motion = step + fabsf(turn) * envelope_radius(&m->shape);
    float guard = (float)m->shape.margin + motion;
    if (c->current.body <= guard || c->current.wing <= guard) {
        /* 只有端点无法证明整步安全时才细分。各子段仍保留运动上界，防止采样漏碰。 */
        float bound = (float)m->shape.margin + motion / 16.0f;
        uint8_t unsafe = c->current.body <= bound || c->current.wing <= bound;
        for (unsigned j = 1u; j < 16u; ++j) {
            float k = (float)j / 16.0f;
            sky_pose_t q = { prev.x + k * dx, prev.y + k * dy, prev.yaw + k * turn };
            sky_clearance_t v = sky_slalom_clearance(m, q);
            reduce(&c->minimum, v);
            if (v.body <= bound || v.wing <= bound) { unsafe = 1u; }
        }
        if (unsafe) { return c->result = SKY_SLALOM_UNSAFE; }
    }
    for (unsigned i = 0; i + 1u < m->count; ++i) {
        int side = crossing(prev, p, m->cones[i], m->cones[i + 1u], &c->side[i]);
        if (!side) { continue; }
        if (i != c->passed) { return c->result = SKY_SLALOM_MISSED; }
        if (side != -(c->passed ? c->last_side : plan->first_side)) {
            return c->result = SKY_SLALOM_WRONG_WAY;
        }
        ++c->passed;
        c->last_side = (int8_t)side;
    }
    if (c->passed + 1u < m->count) {
        sky_xy_t end = m->cones[c->passed + 1u];
        if ((p.x - end.x) * ux + (p.y - end.y) * uy > 0.0f) { return c->result = SKY_SLALOM_MISSED; }
    }
    c->seen = 1u;
    c->previous = p;
    return SKY_SLALOM_OK;
}
