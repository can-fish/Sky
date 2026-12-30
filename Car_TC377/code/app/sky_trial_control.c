#include "code/app/sky_trial_control.h"
#include "code/common/sky_shared.h"
#include "code/common/sky_stamp.h"

/* Provisional upper bounds for isolated ground tests. No timer replaces
 * visual confirmation of an exit, gap crossing or return corridor. */
#define AREA_US 15000000u
#define GAP_US   4000000u
#define TURN_US 10000000u

uint8_t sky_trial_selected(const sky_bench_t *b)
{
    return b->trial.active || b->ground_enabled ||
           (b->menu.enabled && b->menu.page == UI_AUTO_TEST);
}

static uint8_t imu_ok(const sky_bench_t *b, uint32_t now)
{
    return b->attitude.valid && sky_fresh_ms(now, b->attitude.t_sample_us, SKY_AGE_CONTROL_MS);
}

static sky_trial_status_t check_start(const sky_bench_t *b, uint32_t now)
{
    const sky_trial_config_t *c = &b->menu.trial;
    const sky_ground_run_config_t *g = &b->ground_config;
    if (c->mode == TRIAL_OBSERVE) { return TRIAL_PASSIVE; }
    if (c->mode >= TRIAL_COUNT || !c->seconds || c->seconds > SKY_TRIAL_MAX_S ||
        c->max_rpm < SKY_TRIAL_MIN_RPM || c->max_rpm > SKY_TRIAL_MAX_RPM ||
        c->max_rpm % SKY_TRIAL_STEP_RPM) { return TRIAL_SETTINGS; }
    if (!sky_ground_geometry_valid(g)) { return TRIAL_CAL; }
    if (c->mode != TRIAL_STEER)
    {
        if (!sky_ground_config_valid(g)) { return TRIAL_CAL; }
        if (g->crawl_rpm > c->max_rpm - SKY_TRIAL_MARGIN_RPM) { return TRIAL_SETTINGS; }
    }
    if (!imu_ok(b, now)) { return TRIAL_IMU; }
    if (!b->trial.vision_ok) { return TRIAL_VISION; }
    if (b->trial.obs.view != SKY_VIEW_PATH || !sky_ground_path_valid(&b->trial.obs)) { return TRIAL_PATH; }
    if (b->feedback.valid || b->motor.state != SKY_BLDC_IDLE) { return TRIAL_MOVING; }
    return TRIAL_READY;
}

void sky_trial_observe(sky_bench_t *b, uint32_t now)
{
    sky_trial_t *t = &b->trial;
    sky_ground_obs_t *channel = &g_sky_shared.ground_obs;
    if (sky_load_acquire(&channel->middle) & SKY_SNAPSHOT_NEW)
    {
        uint32_t seq = t->obs.seq, stamp = t->obs.t_capture_us;
        t->have = sky_ground_obs_read(channel, &t->obs) != 0;
        /* A rejected observation is distinct from never receiving one. */
        t->vision_issue = TRIAL_OBS_INVALID;
        if (t->active && (t->obs.seq == seq || t->obs.seq - seq >= 0x80000000u ||
            t->obs.t_capture_us == stamp || sky_age_us(t->obs.t_capture_us, stamp) >= 0x80000000u))
        {
            t->have = 0u;
        }
    }
    /* Once aged out, an old snapshot cannot reappear at STM wrap. */
    if (t->have && !sky_fresh_ms(now, t->obs.t_capture_us, SKY_AGE_VISION_MS))
    {
        t->have = 0u;
        t->vision_issue = TRIAL_OBS_EXPIRED;
    }
    t->vision_ok = t->have && sky_ground_fresh(&t->obs, now);
    if (t->vision_ok) { t->vision_issue = TRIAL_OBS_NONE; }
    if (!t->active) { t->block = check_start(b, now); }
}

static void finish(sky_bench_t *b, sky_app_events_t *e, sky_trial_status_t why, uint32_t now)
{
    b->trial.result = why;
    b->trial.active = 0u;
    sky_ground_run_t *r = &b->ground_run;
    if (why == TRIAL_COMPLETE)
    {
        r->phase = SKY_GROUND_FINISHED;
        r->rpm = 0u;
        r->steer_pm = 0;
        e->finished = 1u;
    }
    else
    {
        sky_ground_run_stop(r, SKY_GROUND_CANCELLED);
        e->stop = 1u;
        if (why != TRIAL_TIME && why != TRIAL_KEY)
        {
            sky_gate_ground_fault(&b->gate, now);
        }
    }
    sky_speed_set_target_rpm(&b->speed, 0);
}

void sky_trial_fault(sky_bench_t *b)
{
    if (!b->trial.active) { return; }
    if (b->trial.result == TRIAL_READY) { b->trial.result = TRIAL_FAULT; }
    b->trial.active = 0u;
    sky_ground_run_stop(&b->ground_run, SKY_GROUND_CANCELLED);
    sky_speed_set_target_rpm(&b->speed, 0);
}

static sky_trial_status_t timeout(const sky_trial_t *t, uint32_t now)
{
    if (t->gap && sky_age_us(now, t->gap_us) >= GAP_US) { return TRIAL_GAP_TIMEOUT; }
    if (t->turn && sky_age_us(now, t->turn_us) >= TURN_US) { return TRIAL_TURN_TIMEOUT; }
    if (t->area && sky_age_us(now, t->area_us) >= AREA_US) { return TRIAL_AREA_TIMEOUT; }
    return TRIAL_READY;
}

static sky_trial_status_t advance_trial(sky_bench_t *b, uint32_t now)
{
    sky_trial_t *t = &b->trial;
    sky_ground_run_t *r = &b->ground_run;
    const sky_ground_observation_t *o = &t->obs;
    uint8_t mode = b->menu.trial.mode;
    if (!t->vision_ok) { return TRIAL_VISION; }
    if (!imu_ok(b, now)) { return TRIAL_IMU; }
    if (!sky_ground_path_valid(o)) { return TRIAL_PATH; }
    if (mode == TRIAL_STEER || mode == TRIAL_TRACK)
    {
        if (o->view != SKY_VIEW_PATH) { return TRIAL_ORDER; }
        if (mode == TRIAL_STEER && b->feedback.valid) { return TRIAL_MOVING; }
        r->phase = SKY_GROUND_CRUISE;
        r->steer_pm = sky_ground_steering(&t->limits, o->path_x_mm, o->path_y_mm, r->steer_pm);
        r->rpm = mode == TRIAL_STEER ? 0u : t->limits.crawl_rpm;
        return TRIAL_READY;
    }
    if (mode == TRIAL_CONES && o->view == SKY_VIEW_TERRAIN) { return TRIAL_ORDER; }
    uint8_t passed = r->passed;
    sky_ground_phase_t prev = r->phase;
    sky_ground_run_step(r, &t->limits, o, now, 1u, b->attitude.yaw_ref, b->attitude.yaw_cdeg);
    if (r->phase == SKY_GROUND_STOPPED)
    {
        switch (r->result)
        {
        case SKY_GROUND_OBSERVATION_LOST: return TRIAL_VISION;
        case SKY_GROUND_IMU_LOST: return TRIAL_IMU;
        case SKY_GROUND_PATH_LOST: return TRIAL_PATH;
        case SKY_GROUND_GAP: return TRIAL_GAP;
        case SKY_GROUND_LATE: return TRIAL_LATE;
        default: return TRIAL_ORDER;
        }
    }
    if (r->phase == SKY_GROUND_FINISHED ||
        ((mode == TRIAL_ELEMENT || mode == TRIAL_CONES) && r->completed) ||
        (mode == TRIAL_BYPASS && prev == SKY_GROUND_BYPASS && r->phase == SKY_GROUND_TO_BARREL) ||
        (mode == TRIAL_TURN && r->leg)) { return TRIAL_COMPLETE; }

    /* Zone timeout spans approach and traversal. Only a confirmed crossing
       renews the per-gap deadline, never a repeated detection. */
    uint8_t area = r->phase == SKY_GROUND_APPROACH || r->phase == SKY_GROUND_TERRAIN ||
                   r->phase == SKY_GROUND_CONES || r->phase == SKY_GROUND_BYPASS;
    if (area && !t->area) { t->area_us = now; }
    t->area = area;
    uint8_t gap = r->phase == SKY_GROUND_CONES && r->passed < r->gaps;
    if (gap && (!t->gap || passed != r->passed)) { t->gap_us = now; }
    t->gap = gap;
    uint8_t turn = r->phase == SKY_GROUND_TO_BARREL || r->phase == SKY_GROUND_TURN;
    if (turn && !t->turn) { t->turn_us = now; }
    t->turn = turn;
    /* Isolated tests always approach their subject at the calibrated crawl. */
    if (mode != TRIAL_FULL) { r->rpm = t->limits.crawl_rpm; }
    uint16_t ceiling = b->menu.trial.max_rpm - SKY_TRIAL_MARGIN_RPM;
    if (r->rpm > ceiling) { r->rpm = ceiling; }
    return TRIAL_READY;
}

void sky_trial_control(sky_bench_t *b, sky_app_events_t *e, uint8_t press, uint32_t now)
{
    sky_trial_t *t = &b->trial;
    const sky_trial_config_t *c = &b->menu.trial;
    if (b->app == SKY_APP_STANDBY)
    {
        if (!press || t->block != TRIAL_READY || !e->ready || b->gate.fault) { return; }
        t->limits = b->ground_config;
        t->area = t->gap = t->turn = 0u;
        t->start_us = now;
        t->result = TRIAL_READY;
        b->ground_run = (sky_ground_run_t){0};
        if (c->mode == TRIAL_TURN) { b->ground_run.phase = SKY_GROUND_TO_BARREL; }
        if (c->mode == TRIAL_BYPASS) { b->ground_run.phase = SKY_GROUND_TO_BYPASS; }
        t->active = e->start = 1u;
    }
    else if (b->app != SKY_APP_RUN) { return; }
    else if (t->result != TRIAL_READY) { finish(b, e, t->result, now); return; }
    else if (!t->active || b->gate.fault) { finish(b, e, TRIAL_FAULT, now); return; }
    else if (press) { finish(b, e, TRIAL_KEY, now); return; }
    else if (sky_age_us(now, t->start_us) >= (uint32_t)c->seconds * 1000000u)
    {
        finish(b, e, TRIAL_TIME, now);
        return;
    }
    sky_trial_status_t why = timeout(t, now);
    if (why == TRIAL_READY) { why = advance_trial(b, now); }
    if (why != TRIAL_READY) { finish(b, e, why, now); return; }
    sky_speed_set_target_rpm(&b->speed, b->ground_run.rpm);
}
