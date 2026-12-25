#include "code/estimator/sky_heading.h"
#include "code/estimator/sky_heading_config.h"
#include "code/common/sky_stamp.h"
#include <math.h>

/* 输入来自两角之差或小幅修正，一次回绕即可落入 [-180°, 180°)。 */
static float signed_angle(float cdeg)
{
    if (cdeg >= 18000.0f) { return cdeg - 36000.0f; }
    if (cdeg < -18000.0f) { return cdeg + 36000.0f; }
    return cdeg;
}

static void skip_course(sky_heading_t *h)
{
    h->pending = 0u;
    if (h->state == SKY_HEADING_ALIGN) { h->state = SKY_HEADING_WAIT; }
    if (h->state == SKY_HEADING_FUSED) { h->state = SKY_HEADING_COAST; }
}

static uint8_t disturbed(const sky_heading_t *h, const sky_attitude_t *a)
{
    uint32_t dt = sky_age_us(a->t_sample_us, h->t_sample_us);
    float turn = signed_angle((float)a->yaw_cdeg - h->last_yaw_cdeg);
    return fabsf(turn) * 10000.0f > (float)dt * SKY_HEADING_TURN_DPS ||
           a->lateral_mg > SKY_HEADING_LATERAL_MG || a->lateral_mg < -SKY_HEADING_LATERAL_MG ||
           a->vertical_mg > SKY_HEADING_VERTICAL_MG || a->vertical_mg < -SKY_HEADING_VERTICAL_MG;
}

static void correct(sky_heading_t *h, const sky_gps_t *gps)
{
    float offset = signed_angle((float)gps->fix.course_cdeg - h->epoch_yaw_cdeg);
    float error = signed_angle(offset - h->offset_cdeg);
    if (!h->valid)
    {
        /* 比较两次 GPS 与同步 Yaw 的偏移，跨越真北时也取短弧中点。 */
        if (h->state != SKY_HEADING_ALIGN || fabsf(error) > SKY_HEADING_ALIGN_CDEG)
        {
            h->offset_cdeg = offset;
            h->last_course_us = gps->t_sample_us;
            h->state = SKY_HEADING_ALIGN;
            return;
        }
        h->offset_cdeg = signed_angle(h->offset_cdeg + 0.5f * error);
    }
    else
    {
        if (fabsf(error) > SKY_HEADING_REJECT_CDEG)
        {
            h->state = SKY_HEADING_COAST;
            return;
        }
        /* 一笔新观测只修正一次。断线后首帧最多计入 1 s，避免突然追赶。 */
        float dt = (float)sky_age_us(gps->t_sample_us, h->last_course_us) * 0.000001f;
        if (dt > 1.0f) { dt = 1.0f; }
        float correction = error * dt / (SKY_HEADING_TAU_S + dt);
        float limit = SKY_HEADING_SLEW_CDEG_S * dt;
        if (correction > limit) { correction = limit; }
        if (correction < -limit) { correction = -limit; }
        h->offset_cdeg = signed_angle(h->offset_cdeg + correction);
    }
    h->last_course_us = gps->t_sample_us;
    h->state = SKY_HEADING_FUSED;
    ++h->updates;
}

static void observe(sky_heading_t *h, const sky_gps_t *gps, uint32_t now_us)
{
    if (gps->seq != h->gps_seq)
    {
        h->gps_seq = gps->seq;
        h->epoch_yaw_cdeg = h->last_yaw_cdeg;
        h->pending = 1u;
    }
    if (h->blocked || gps->state != SKY_GPS_OK || !gps->fix.valid ||
        !sky_fresh_ms(now_us, gps->t_sample_us, SKY_GPS_TIMEOUT_MS))
    {
        skip_course(h);
        return;
    }
    if (!h->pending) { return; }
    if (!sky_fresh_ms(now_us, gps->t_sample_us, SKY_HEADING_PAIR_MS))
    {
        skip_course(h);
        return;
    }
    /* GGA 先到时同一 seq 稍后才有速度。RMC 先到时短暂留出同组 GGA 否决失效定位的时间。 */
    if (!gps->have_rmc || (!gps->have_gga && sky_age_us(now_us, gps->t_sample_us) < 30000u)) { return; }
    if (!gps->fix.course_valid || !gps->fix.speed_valid || gps->fix.speed_mm_s < SKY_HEADING_MIN_MM_S)
    {
        skip_course(h);
        return;
    }
    h->pending = 0u;
    correct(h, gps);
}

void sky_heading_update(sky_heading_t *h, const sky_attitude_t *a, const sky_gps_t *gps,
                        uint32_t now_us, uint8_t allow_course)
{
    if (!a->valid || !sky_fresh_ms(now_us, a->t_sample_us, SKY_AGE_CONTROL_MS))
    {
        if (h->state != SKY_HEADING_OFF) { *h = (sky_heading_t){0}; }
        return;
    }
    if (h->state == SKY_HEADING_OFF || h->yaw_ref != a->yaw_ref)
    {
        /* 上电、S5 成功或失联重对准后，仅接受新基准之后的定位。 */
        *h = (sky_heading_t){ .state = SKY_HEADING_WAIT, .yaw_ref = a->yaw_ref,
                              .gps_seq = gps->seq, .blocked = 1u, .blocked_us = now_us };
    }
    if (!allow_course || (a->seq != h->seq && disturbed(h, a)))
    {
        h->blocked = 1u;
        h->blocked_us = now_us;
    }
    else if (h->blocked && !sky_fresh_ms(now_us, h->blocked_us, SKY_HEADING_SETTLE_MS))
    {
        h->blocked = 0u;
    }
    h->last_yaw_cdeg = a->yaw_cdeg;
    h->t_sample_us = a->t_sample_us;
    h->seq = a->seq;

    if (h->valid && !sky_fresh_ms(now_us, h->last_course_us, SKY_HEADING_COAST_MS))
    {
        h->state = SKY_HEADING_WAIT;
        h->valid = 0u;
    }
    else if ((h->state == SKY_HEADING_FUSED || h->state == SKY_HEADING_ALIGN) &&
             !sky_fresh_ms(now_us, h->last_course_us, SKY_GPS_TIMEOUT_MS))
    {
        h->state = h->valid ? SKY_HEADING_COAST : SKY_HEADING_WAIT;
    }
    observe(h, gps, now_us);
    h->valid = h->state == SKY_HEADING_FUSED || h->state == SKY_HEADING_COAST;
    h->heading_cdeg = 0u;
    if (h->valid)
    {
        float heading = (float)a->yaw_cdeg + h->offset_cdeg;
        if (heading < 0.0f) { heading += 36000.0f; }
        uint16_t rounded = (uint16_t)(heading + 0.5f);
        h->heading_cdeg = rounded == 36000u ? 0u : rounded;
    }
}
