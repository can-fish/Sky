#include "code/estimator/sky_attitude.h"
#include "code/estimator/sky_attitude_config.h"
#include "code/common/sky_stamp.h"
#include <math.h>

#define DEG_TO_RAD 0.01745329252f
#define RAD_TO_CDEG 5729.5779513f

static sky_vec3_t cross(sky_vec3_t a, sky_vec3_t b)
{
    return (sky_vec3_t){a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

static float dot(sky_vec3_t a, sky_vec3_t b)
{
    return a.x*b.x + a.y*b.y + a.z*b.z;
}

static sky_vec3_t scale(sky_vec3_t v, float k)
{
    return (sky_vec3_t){v.x*k, v.y*k, v.z*k};
}

static sky_vec3_t difference(sky_vec3_t a, sky_vec3_t b)
{
    return (sky_vec3_t){a.x-b.x, a.y-b.y, a.z-b.z};
}

static sky_vec3_t axis(int n)
{
    return (sky_vec3_t){(float)((n == 1) - (n == -1)), (float)((n == 2) - (n == -2)),
                        (float)((n == 3) - (n == -3))};
}

/* mg → g，mdps → °/s。先按安装方向映射，六轴原始诊断仍按模块坐标输出。 */
static sky_vec3_t body(const int32_t v[3])
{
    sky_vec3_t forward = axis(SKY_ATT_FORWARD_AXIS);
    sky_vec3_t up = axis(SKY_IMU_GRAVITY_AXIS);
    sky_vec3_t p = {(float)v[0]*0.001f, (float)v[1]*0.001f, (float)v[2]*0.001f};
    return (sky_vec3_t){dot(p, forward), dot(p, cross(forward, up)), -dot(p, up)};
}

static sky_vec3_t down(sky_quat_t q)
{
    return (sky_vec3_t){2.0f*(q.x*q.z - q.w*q.y), 2.0f*(q.y*q.z + q.w*q.x),
                        1.0f - 2.0f*(q.x*q.x + q.y*q.y)};
}

/* q ← q ⊗ [1, Δθ/2]，归一化。dt 来自相邻的 IMU 采样时间戳。 */
static void rotate(sky_quat_t *q, sky_vec3_t delta)
{
    sky_vec3_t h = scale(delta, 0.5f);
    sky_quat_t p = {
        q->w - q->x*h.x - q->y*h.y - q->z*h.z,
        q->x + q->w*h.x + q->y*h.z - q->z*h.y,
        q->y + q->w*h.y + q->z*h.x - q->x*h.z,
        q->z + q->w*h.z + q->x*h.y - q->y*h.x
    };
    float k = 1.0f / sqrtf(p.w*p.w + p.x*p.x + p.y*p.y + p.z*p.z);
    *q = (sky_quat_t){p.w*k, p.x*k, p.y*k, p.z*k};
}

static void invalidate(sky_attitude_t *a)
{
    a->valid = 0u;
    a->stable_count = 0u;
    a->acc_weight_pct = 0u;
    a->weight = 0.0f;
}

/* 静止时比力与重力方向相反，按 Z-Y-X 角初始化，航向取 0。 */
static void align_gravity(sky_attitude_t *a, sky_vec3_t g)
{
    float horizontal = sqrtf(g.y*g.y + g.z*g.z);
    if (horizontal < 0.05f) { invalidate(a); return; }
    float half_roll = 0.5f * atan2f(g.y, g.z);
    float half_pitch = 0.5f * atan2f(-g.x, horizontal);
    float sr = sinf(half_roll), cr = cosf(half_roll);
    float sp = sinf(half_pitch), cp = cosf(half_pitch);
    a->q = (sky_quat_t){cr*cp, sr*cp, cr*sp, -sr*sp};
    a->weight = 1.0f;
    a->lateral_g = 0.0f;
    a->stable_count = 0u;
    a->valid = 1u;
    ++a->yaw_ref;
}

static void try_realign(sky_attitude_t *a, sky_vec3_t g, sky_vec3_t rate, uint8_t allowed)
{
    float norm2 = dot(g, g);
    sky_vec3_t diff = difference(g, a->stable_mean);
    if (!allowed || dot(rate, rate) > 4.0f || norm2 < 0.81f || norm2 > 1.21f ||
        (a->stable_count && dot(diff, diff) > 0.0025f))
    {
        a->stable_count = 0u;
        return;
    }
    ++a->stable_count;
    if (a->stable_count == 1u) { a->stable_mean = g; }
    else
    {
        a->stable_mean = difference(a->stable_mean, scale(diff, -1.0f / (float)a->stable_count));
    }
    if (a->stable_count >= SKY_ATT_RELOCK_SAMPLES) { align_gravity(a, a->stable_mean); }
}

static float taper(float value, float low, float high)
{
    if (value <= low) { return 1.0f; }
    if (value >= high) { return 0.0f; }
    return (high - value) / (high - low);
}

static void propagate(sky_attitude_t *a, sky_vec3_t measured, sky_vec3_t rate, float dt)
{
    rotate(&a->q, scale(rate, DEG_TO_RAD * dt));
    sky_vec3_t predicted = down(a->q);
    float norm = sqrtf(dot(measured, measured));
    float weight = taper(fabsf(norm - 1.0f), SKY_ATT_NORM_LOW, SKY_ATT_NORM_HIGH);
    /* 弯中即使模长接近 1 g，方向也会被侧向加速度拉偏。 */
    weight *= taper(fabsf(dot(rate, predicted)), SKY_ATT_TURN_LOW_DPS, SKY_ATT_TURN_HIGH_DPS);
    if (weight > 0.0f)
    {
        measured = scale(measured, 1.0f / norm);
        sky_vec3_t diff = difference(measured, predicted);
        weight *= taper(sqrtf(dot(diff, diff)), SKY_ATT_DIFF_LOW, SKY_ATT_DIFF_HIGH);
    }
    /* 冲击时立即减权，恢复约需 0.25 s。重力残差只修正倾斜。 */
    float recovered = a->weight + 4.0f * dt;
    a->weight = weight < recovered ? weight : recovered;
    if (a->weight > 0.0f)
    {
        rotate(&a->q, scale(cross(measured, predicted), SKY_ATT_TILT_GAIN * a->weight * dt));
    }
}

static int16_t nearest(float x)
{
    return (int16_t)(x >= 0.0f ? x + 0.5f : x - 0.5f);
}

static void publish(sky_attitude_t *a, sky_vec3_t force, float dt)
{
    sky_quat_t q = a->q;
    sky_vec3_t g = down(q);
    float horizontal = sqrtf(g.y*g.y + g.z*g.z);
    /* 接近竖直时横滚与航向不可单独解释。 */
    if (!(horizontal >= 0.05f)) { invalidate(a); return; }
    a->roll_cdeg = nearest(atan2f(g.y, g.z) * RAD_TO_CDEG);
    a->pitch_cdeg = nearest(atan2f(-g.x, horizontal) * RAD_TO_CDEG);
    a->yaw_cdeg = nearest(atan2f(2.0f*(q.w*q.z + q.x*q.y),
                                 1.0f - 2.0f*(q.y*q.y + q.z*q.z)) * RAD_TO_CDEG);
    if (a->yaw_cdeg == 18000) { a->yaw_cdeg = -18000; }
    a->acc_weight_pct = (uint8_t)(a->weight * 100.0f + 0.5f);
    a->lateral_g += (force.y + g.y - a->lateral_g) * dt / (0.06f + dt);
    a->lateral_mg = nearest(a->lateral_g * 1000.0f);
    a->vertical_mg = nearest((force.z + g.z) * 1000.0f);
}

void sky_attitude_update(sky_attitude_t *a, const sky_imu_t *imu, uint32_t now_us, uint8_t can_align)
{
    if (!imu->gyro_zero || !imu->valid || !sky_fresh_ms(now_us, imu->t_sample_us, SKY_AGE_CONTROL_MS))
    {
        invalidate(a);
        return;
    }
    if (a->seen && a->seq == imu->seq) { return; }
    uint32_t us = sky_age_us(imu->t_sample_us, a->t_sample_us);
    a->seq = imu->seq;
    a->t_sample_us = imu->t_sample_us;
    a->seen = 1u;
    sky_vec3_t rate = body(imu->gyro_mdps);
    sky_vec3_t force = body(imu->acc_mg);
    if (fabsf(rate.x) >= 1950.0f || fabsf(rate.y) >= 1950.0f || fabsf(rate.z) >= 1950.0f)
    {
        invalidate(a);
        return;
    }
    if (!us || us > SKY_AGE_CONTROL_MS * 1000u) { invalidate(a); }
    float dt = (float)us * 0.000001f;
    if (imu->zero_seq == imu->seq)
    {
        /* 仅成功的上电/S5 标定更新基准，按键、停车和失败的标定不会重置航向。 */
        align_gravity(a, scale(body(imu->rest_mg), -1.0f));
        dt = 0.0f;
    }
    else if (!a->valid)
    {
        if (us > SKY_IMU_PERIOD_US + 2500u) { a->stable_count = 0u; }
        try_realign(a, scale(force, -1.0f), rate, can_align && imu->cal != SKY_IMU_CAL_BUSY);
        dt = 0.0f;
    }
    else
    {
        propagate(a, scale(force, -1.0f), rate, dt);
    }
    if (a->valid)
    {
        /* 只随新的 IMU 样本更新，重对准时丢弃旧滤波历史。 */
        if (dt == 0.0f) { a->yaw_rate_dps = rate.z; }
        else { a->yaw_rate_dps += (rate.z - a->yaw_rate_dps) * dt / (SKY_ATT_RATE_TAU_S + dt); }
        publish(a, force, dt);
    }
}
