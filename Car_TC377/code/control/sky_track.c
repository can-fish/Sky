#include "code/control/sky_track.h"
#include "code/common/sky_stamp.h"
#include "code/estimator/sky_ground.h"
#include <math.h>

static int32_t rounded(float x)
{
    return (int32_t)(x + (x < 0.0f ? -0.5f : 0.5f));
}

static sky_track_status_t cancel(sky_track_t *ctrl, sky_track_status_t why)
{
    *ctrl = (sky_track_t){ .status = why };
    return why;
}

/* 沿程窗口内比较各段与当前段的单位方向。取最大变化，防止 S 弯的左右转角相互抵消。
 * 越接近拐点，缩短幅度越大。横向偏差另作有限修正，不重复加入转角反馈。 */
static uint32_t preview(const sky_route_t *r, uint32_t speed)
{
    uint32_t base = 500u + speed * 35u / 100u;
    if (base > SKY_TRACK_MAX_LOOK_MM) { base = SKY_TRACK_MAX_LOOK_MM; }
    if (base < SKY_TRACK_MIN_LOOK_MM) { base = SKY_TRACK_MIN_LOOK_MM; }
    uint8_t i = r->fix.segment;
    const sky_route_point_t *p = r->points;
    float ax = (float)(p[i + 1u].x_mm - p[i].x_mm);
    float ay = (float)(p[i + 1u].y_mm - p[i].y_mm);
    float length = sqrtf(ax * ax + ay * ay);
    float bend = 0.0f;
    for (++i; i + 1u < r->count; ++i) {
        uint32_t ahead = r->distance_mm[i] - r->fix.along_mm;
        if (ahead >= base) { break; }
        float bx = (float)(p[i + 1u].x_mm - p[i].x_mm);
        float by = (float)(p[i + 1u].y_mm - p[i].y_mm);
        float dot = (ax * bx + ay * by) / (length * sqrtf(bx * bx + by * by));
        float change = dot <= 0.0f ? 1.0f : dot >= 1.0f ? 0.0f : sqrtf(1.0f - dot * dot);
        float reduction = 0.5f * change * (float)(base - ahead);
        if (reduction > bend) { bend = reduction; }
    }
    float look = (float)base - bend - 0.25f * fabsf((float)r->fix.lateral_mm);
    return look < SKY_TRACK_MIN_LOOK_MM ? SKY_TRACK_MIN_LOOK_MM : (uint32_t)(look + 0.5f);
}

/* 按折线里程插值，允许前视目标跨过多个短线段，不改变路线投影进度。 */
static void target(sky_track_t *ctrl, const sky_route_t *r)
{
    uint8_t i = r->fix.segment;
    uint32_t s = r->fix.along_mm + ctrl->look_mm;
    while (i + 2u < r->count && s > r->distance_mm[i + 1u]) { ++i; }
    float k = (float)(s - r->distance_mm[i]) / (float)(r->distance_mm[i + 1u] - r->distance_mm[i]);
    const sky_route_point_t *a = &r->points[i], *b = a + 1;
    ctrl->segment = i;
    ctrl->target_x_mm = a->x_mm + rounded(k * (float)(b->x_mm - a->x_mm));
    ctrl->target_y_mm = a->y_mm + rounded(k * (float)(b->y_mm - a->y_mm));
}

sky_track_status_t sky_track_update(sky_track_t *ctrl, const sky_route_t *r,
                                    const sky_course_t *c, const sky_fused_state_t *p,
                                    uint32_t now_us)
{
    const uint8_t required = SKY_VALID_POS | SKY_VALID_HEADING | SKY_VALID_SPEED;
    if (!c || (c->phase != SKY_C_CRUISE && c->phase != SKY_C_ELEMENT &&
        c->phase != SKY_C_APPROACH && c->phase != SKY_C_RUNUP && c->phase != SKY_C_RECOVER &&
        c->phase != SKY_C_TURN && c->phase != SKY_C_ALIGN)) {
        return cancel(ctrl, SKY_TRACK_INACTIVE);
    }
    if (!p || (p->valid_mask & required) != required || p->v_mm_s <= 0 ||
        (uint32_t)p->v_mm_s > SKY_GROUND_SPEED_MM_S || p->heading_mrad < 0 || p->heading_mrad > 6283) {
        return cancel(ctrl, SKY_TRACK_BAD_STATE);
    }
    if (!sky_fresh_ms(now_us, p->t_us, SKY_AGE_CONTROL_MS)) { return cancel(ctrl, SKY_TRACK_STALE); }
    if (!r || !r->points || !r->fix.valid || r->fix.result != SKY_R_OK || r->leg != c->leg ||
        r->last_seq != p->seq || r->last_us != p->t_us || r->count > SKY_ROUTE_MAX_POINTS ||
        r->fix.segment + 1u >= r->count || r->fix.along_mm < r->distance_mm[r->fix.segment] ||
        r->fix.along_mm > r->distance_mm[r->fix.segment + 1u]) {
        return cancel(ctrl, SKY_TRACK_BAD_ROUTE);
    }

    uint32_t dt = ctrl->valid ? sky_age_us(p->t_us, ctrl->t_us) : 10000u;
    if (ctrl->valid && ctrl->seq == p->seq && !dt) { return ctrl->status; }
    if (ctrl->valid && (!dt || dt > SKY_AGE_CONTROL_MS * 1000u ||
                        p->seq == ctrl->seq || p->seq - ctrl->seq >= 0x80000000u)) {
        return cancel(ctrl, SKY_TRACK_STALE);
    }
    uint32_t left = r->distance_mm[r->count - 1u] - r->fix.along_mm;
    if (left <= SKY_TRACK_END_MM) {
        const sky_route_point_t *end = &r->points[r->count - 1u];
        float dx = (float)end->x_mm - (float)p->x_mm, dy = (float)end->y_mm - (float)p->y_mm;
        if (dx * dx + dy * dy <= SKY_TRACK_END_MM * SKY_TRACK_END_MM) {
            return cancel(ctrl, SKY_TRACK_END);
        }
    }
    ctrl->look_mm = preview(r, (uint32_t)p->v_mm_s);
    if (ctrl->look_mm > left) { ctrl->look_mm = left; }
    target(ctrl, r);

    /* 东、北坐标转到车体前、右。Pure Pursuit 用目标弦长平方，不能用折线长平方。 */
    float dx = (float)ctrl->target_x_mm - (float)p->x_mm;
    float dy = (float)ctrl->target_y_mm - (float)p->y_mm;
    float angle = 0.001f * (float)p->heading_mrad;
    float sn = sinf(angle), cs = cosf(angle);
    float forward = dx * sn + dy * cs;
    float right = dx * cs - dy * sn;
    if (forward <= 0.0f || !left) { return cancel(ctrl, SKY_TRACK_BEHIND); }
    int32_t want = rounded(1000.0f * atanf(2.0f * SKY_TRACK_WHEELBASE_MM * right / (dx * dx + dy * dy)));
    if (want > SKY_TRACK_LIMIT_MRAD) { want = SKY_TRACK_LIMIT_MRAD; }
    if (want < -SKY_TRACK_LIMIT_MRAD) { want = -SKY_TRACK_LIMIT_MRAD; }
    ctrl->desired_mrad = want;
    /* 迟到不补做多个控制步。拒收后的首帧从零角度开始。 */
    int32_t limit = dt < 10000u ? (int32_t)(dt * SKY_TRACK_STEP_MRAD / 10000u) : SKY_TRACK_STEP_MRAD;
    if (want > ctrl->steer_mrad + limit) { want = ctrl->steer_mrad + limit; }
    if (want < ctrl->steer_mrad - limit) { want = ctrl->steer_mrad - limit; }
    ctrl->steer_mrad = want;
    ctrl->seq = p->seq;
    ctrl->t_us = p->t_us;
    ctrl->valid = 1u;
    return ctrl->status = SKY_TRACK_OK;
}
