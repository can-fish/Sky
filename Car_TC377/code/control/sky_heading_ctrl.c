#include "code/control/sky_heading_ctrl.h"
#include "code/common/sky_stamp.h"

void sky_heading_ctrl_reset(sky_heading_ctrl_t *c)
{
    /* 固定航向跨停车保留，HOLD 每次有效接管重新锁定。 */
    uint8_t fixed = c->mode == SKY_HCTRL_FIXED;
    *c = (sky_heading_ctrl_t){ .enabled = c->enabled, .mode = c->mode, .target_valid = fixed,
                               .target_cdeg = fixed ? c->target_cdeg : 0u };
}

static uint16_t set_fixed_target(sky_heading_ctrl_t *c, int32_t cdeg, uint8_t confirmed)
{
    cdeg %= 36000;
    if (cdeg < 0) { cdeg += 36000; }
    /* 只有人工确认（下发新目标）解除大偏差锁存，导航的连续方位更新不解除。 */
    if (confirmed && (c->mode != SKY_HCTRL_FIXED || c->target_cdeg != cdeg)) { c->large_error = 0u; }
    c->mode = SKY_HCTRL_FIXED;
    c->target_cdeg = (uint16_t)cdeg;
    c->target_valid = 1u;
    return c->target_cdeg;
}

uint16_t sky_heading_ctrl_set_target(sky_heading_ctrl_t *c, int32_t cdeg)
{
    return set_fixed_target(c, cdeg, 1u);
}

uint16_t sky_heading_ctrl_set_nav_target(sky_heading_ctrl_t *c, int32_t cdeg)
{
    return set_fixed_target(c, cdeg, 0u);
}

void sky_heading_ctrl_init(sky_heading_ctrl_t *c)
{
    *c = (sky_heading_ctrl_t){ .enabled = SKY_HCTRL_ENABLED, .mode = SKY_HCTRL_MODE };
    if (c->mode == SKY_HCTRL_FIXED) { sky_heading_ctrl_set_target(c, SKY_HCTRL_TARGET_CDEG); }
}

static void withdraw(sky_heading_ctrl_t *c, sky_hctrl_state_t state, sky_hctrl_reason_t reason)
{
    c->state = state;
    c->reason = reason;
    c->request_pm = 0;
    c->p_pm = 0;
    c->d_pm = 0;
    c->limited = 0u;
}

static sky_hctrl_reason_t check_input(const sky_hctrl_input_t *in, uint32_t now_us, uint8_t active)
{
    const sky_attitude_t *a = in->att;
    const sky_heading_t *h = in->heading;
    const sky_gps_t *gps = in->gps;
    if (!in->drive_ready) { return SKY_HCTRL_DRIVE; }
    if (in->hold) { return SKY_HCTRL_HOLD; }
    if (!a->valid || !sky_fresh_ms(now_us, a->t_sample_us, SKY_AGE_CONTROL_MS) ||
        !(a->yaw_rate_dps > -1950.0f && a->yaw_rate_dps < 1950.0f)) { return SKY_HCTRL_IMU_LOST; }
    if (!h->valid || h->heading_cdeg >= 36000u || h->yaw_ref != a->yaw_ref ||
        h->seq != a->seq || !sky_fresh_ms(now_us, h->t_sample_us, SKY_AGE_CONTROL_MS) ||
        (h->state != SKY_HEADING_FUSED && h->state != SKY_HEADING_COAST)) { return SKY_HCTRL_NO_HEADING; }
    if (gps->fix.speed_valid && gps->fix.speed_mm_s < SKY_HCTRL_MIN_MM_S) { return SKY_HCTRL_LOW_SPEED; }
    if (!sky_fresh_ms(now_us, h->last_course_us, SKY_HCTRL_COAST_MS)) { return SKY_HCTRL_COAST_TIMEOUT; }

    /* 首次接管和重新接管均需当前 RMC 已被融合采纳。运行中允许短时推算和 GGA/RMC 到达间隙。 */
    if (!active && (h->state != SKY_HEADING_FUSED || gps->state != SKY_GPS_OK ||
                    !gps->fix.valid || !gps->fix.speed_valid || !gps->fix.course_valid ||
                    gps->t_sample_us != h->last_course_us ||
                    !sky_fresh_ms(now_us, gps->t_sample_us, SKY_GPS_TIMEOUT_MS)))
    {
        return SKY_HCTRL_NO_HEADING;
    }
    return SKY_HCTRL_NONE;
}

static int16_t rounded(float x)
{
    return (int16_t)(x < 0.0f ? x - 0.5f : x + 0.5f);
}

static void regulate(sky_heading_ctrl_t *c, float yaw_rate_dps)
{
    int32_t e = c->error_cdeg;
    if (e >= -SKY_HCTRL_DEADBAND_CDEG && e <= SKY_HCTRL_DEADBAND_CDEG) { e = 0; }
    /* 死区内仍保留陀螺阻尼。GPS 修正和设定值变化不会产生微分冲击。 */
    c->p_pm = rounded(SKY_HCTRL_KP * (float)e / 100.0f);
    c->d_pm = rounded(-SKY_HCTRL_KD * yaw_rate_dps);
    int32_t raw = (int32_t)c->p_pm + c->d_pm;
    int32_t out = raw;
    if (out > SKY_HCTRL_MAX_PM) { out = SKY_HCTRL_MAX_PM; }
    if (out < -SKY_HCTRL_MAX_PM) { out = -SKY_HCTRL_MAX_PM; }
    if (out > c->request_pm + SKY_HCTRL_STEP_PM) { out = c->request_pm + SKY_HCTRL_STEP_PM; }
    if (out < c->request_pm - SKY_HCTRL_STEP_PM) { out = c->request_pm - SKY_HCTRL_STEP_PM; }
    c->limited = out != raw;
    c->request_pm = (int16_t)out;
}

void sky_heading_ctrl_step(sky_heading_ctrl_t *c, const sky_hctrl_input_t *in, uint32_t now_us)
{
    const sky_heading_t *h = in->heading;
    if (!c->enabled || !in->running)
    {
        if (c->state != SKY_HCTRL_OFF) { sky_heading_ctrl_reset(c); }
        return;
    }
    if (in->manual)
    {
        if (c->mode == SKY_HCTRL_HOLD_CURRENT) { c->target_valid = 0u; c->large_error = 0u; }
        withdraw(c, SKY_HCTRL_MANUAL, SKY_HCTRL_OVERRIDE);
        return;
    }
    if (c->state == SKY_HCTRL_MANUAL)
    {
        c->released_us = now_us;
        c->release_pending = 1u;
    }
    if (c->release_pending && sky_age_us(now_us, c->released_us) < SKY_HCTRL_RELEASE_MS * 1000u)
    {
        withdraw(c, SKY_HCTRL_WAIT, SKY_HCTRL_RELEASE);
        return;
    }
    c->release_pending = 0u;
    uint8_t active = c->state == SKY_HCTRL_AUTO;
    sky_hctrl_reason_t reason = check_input(in, now_us, active);
    if (c->yaw_ref != in->att->yaw_ref)
    {
        c->yaw_ref = in->att->yaw_ref;
        if (c->mode == SKY_HCTRL_HOLD_CURRENT) { c->target_valid = 0u; }
        if (active) { reason = SKY_HCTRL_NO_HEADING; }
    }
    if (reason != SKY_HCTRL_NONE)
    {
        uint8_t lost = active || c->state == SKY_HCTRL_INVALID;
        withdraw(c, lost ? SKY_HCTRL_INVALID : SKY_HCTRL_WAIT, reason);
        return;
    }
    if (!c->target_valid)
    {
        if (!in->control_due) { withdraw(c, SKY_HCTRL_WAIT, SKY_HCTRL_NONE); return; }
        c->target_cdeg = h->heading_cdeg;
        c->target_valid = 1u;
    }
    int32_t error = (int32_t)c->target_cdeg - (int32_t)h->heading_cdeg;
    if (error >= 18000) { error -= 36000; }
    if (error < -18000) { error += 36000; }
    c->error_cdeg = (int16_t)error;
    if (c->large_error || error > SKY_HCTRL_MAX_ERROR_CDEG || error < -SKY_HCTRL_MAX_ERROR_CDEG)
    {
        c->large_error = 1u;
        withdraw(c, SKY_HCTRL_INVALID, SKY_HCTRL_LARGE_ERROR);
        return;
    }
    if (!in->control_due || (active && c->last_seq == h->seq)) { return; }
    c->last_seq = h->seq;
    c->state = SKY_HCTRL_AUTO;
    c->reason = SKY_HCTRL_NONE;
    regulate(c, in->att->yaw_rate_dps);
}
