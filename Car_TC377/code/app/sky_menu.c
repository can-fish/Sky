#include "code/app/sky_workers.h"
#include "code/common/sky_shared.h"
#include "code/common/sky_stamp.h"
#include "code/bsp/sky_key.h"
#include "code/bsp/sky_vision_store.h"

void sky_menu_enable(sky_bench_t *b)
{
    b->menu = (sky_menu_t){ .enabled = 1, .page = UI_CAMERA, .generation = 1,
                            .trial = SKY_TRIAL_DEFAULT };
    sky_bench_enable_timer(b);
}

static void publish(const sky_bench_t *b, const sky_menu_t *m, const sky_tuning_t *tune,
                    const sky_map_t *map, uint32_t now)
{
    sky_panel_data_t p = {
        .time_us = now, .generation = m->generation,
        .map = *map,
        .odo_x = (int32_t)b->odometry.x_mm, .odo_y = (int32_t)b->odometry.y_mm,
        .fused_x=(int32_t)b->pose.out.x_mm,.fused_y=(int32_t)b->pose.out.y_mm,
        .pose_state=b->pose.out.state,.map_edit=m->map_edit,.map_cursor=m->map_cursor,
        .page = m->page, .selected = m->selected,
        .timed = b->timer == TIMER_RUN ? b->menu.timed : m->timed,
        .timed_save = m->timed_save,
        .trial = b->trial.active ? b->menu.trial : m->trial,
        .block = b->trial.block, .result = b->trial.result,
        .phase = b->ground_run.phase, .leg = b->ground_run.leg,
        .passed = b->ground_run.passed, .completed = b->ground_run.completed,
        .vision_ok = b->trial.vision_ok, .vision_issue = b->trial.vision_issue,
        .view = b->trial.obs.view,
        .quality = b->trial.obs.quality, .path_x = b->trial.obs.path_x_mm,
        .path_y = b->trial.obs.path_y_mm,
        .driver_diag = b->feedback.driver_diag, .fault_driver_diag = b->fault_driver_diag,
        .pwm_rearm = b->pwm_rearm,
        .fault_loss = b->fault_loss, .fault_pm = b->fault_pm, .fault_rpm = b->fault_rpm,
        .tune = *tune, .field = m->field, .timer = b->timer,
        .app = b->app, .fault = b->gate.fault, .ground = b->ground_enabled,
        .imu = b->imu.device.state, .cal = b->imu.cal, .attitude = b->attitude.valid,
        .roll = b->attitude.roll_cdeg, .pitch = b->attitude.pitch_cdeg, .yaw = b->attitude.yaw_cdeg,
        .gps = b->gps.state, .sats = b->gps.have_gga ? b->gps.fix.satellites : 255u,
        .speed_mm_s = b->gps.fix.speed_mm_s,
        .fb = b->feedback.state, .rpm = b->feedback.rpm, .target = b->speed.target_rpm,
        .servo = b->servo.ready, .pulse = b->servo.pulse_us
    };
    /* TASKING E231: evaluate runtime predicates outside the aggregate initializer. */
    p.odo_valid = b->odometry.valid && b->odometry.continuity;
    p.scaled = b->odometry.mm_per_turn > 0;
    p.fused_valid = b->pose.out.position_valid && b->pose.out.frame == SKY_POSE_FRAME_MAP &&
                    b->map_origin.valid && b->map_origin.generation == m->map_origin_epoch;
    /* A page switch can precede CPU0's first check of the new selection. */
    if (m->page == UI_AUTO_TEST && b->app == SKY_APP_STANDBY &&
        (b->menu.generation != m->generation || !sky_trial_equal(b->menu.trial, m->trial)))
    {
        p.block = TRIAL_SETTINGS;
    }
    if (b->trial.active)
    {
        uint32_t used = sky_age_us(now, b->trial.start_us) / 1000000u;
        if (used < p.trial.seconds) { p.left_s = (uint16_t)(p.trial.seconds - used); }
    }
    else if (b->timed_enabled && m->page != UI_AUTO_TEST)
    {
        uint32_t elapsed = sky_age_us(now, b->timed_start_us) / 1000u;
        p.target = p.timed.rpm;
        if (b->timer == TIMER_RUN && elapsed < p.timed.ms)
        {
            p.remaining_ms = (uint16_t)(p.timed.ms - elapsed);
            p.timed_decel = b->speed.decel_steps != 0u;
        }
    }
    p.speed_valid = b->gps.fix.valid && b->gps.fix.speed_valid;
    /* Same CPU2 consumer as UART. Never give CPU1 direct access to front_latest. */
    sky_front_get(&p.tof);
    sky_panel_post(&p);
}

/* One event per press. Combinations require a complete release. */
static uint8_t button(sky_menu_t *m, uint8_t keys)
{
    if (keys != m->candidate) { m->candidate = keys; m->count = 0; m->repeat_ms = 0; }
    if (keys & (keys - 1u)) { m->armed = 0; }
    if (m->count >= 20u || ++m->count < 20u) { return 0; }
    if (!keys) { m->armed = 1; return 0; }
    if (!m->armed) { return 0; }
    m->armed = 0;
    return keys;
}

static void edit_trial(sky_menu_t *m, uint8_t event)
{
    sky_trial_config_t *c = &m->trial;
    if (event == SKY_KEY_RIGHT) { m->field = (m->field + 1u) % 3u; return; }
    if (event != SKY_KEY_DRIVE && event != SKY_KEY_LEFT) { return; }
    uint8_t up = event == SKY_KEY_DRIVE;
    if (!m->field)
    {
        c->mode = (c->mode + (up ? 1u : TRIAL_COUNT - 1u)) % TRIAL_COUNT;
    }
    else if (m->field == 1u)
    {
        if (up && c->max_rpm < SKY_TRIAL_MAX_RPM) { c->max_rpm += SKY_TRIAL_STEP_RPM; }
        if (!up && c->max_rpm > SKY_TRIAL_MIN_RPM) { c->max_rpm -= SKY_TRIAL_STEP_RPM; }
    }
    else
    {
        if (up && c->seconds < SKY_TRIAL_MAX_S) { c->seconds += c->seconds < 10u ? 1u : 5u; }
        if (!up && c->seconds > 1u) { c->seconds -= c->seconds <= 10u ? 1u : 5u; }
    }
}

/* CPU2 owns navigation and calibration events. Drive keys stay local to CPU0. */
void sky_menu_service(sky_worker_t *w, uint32_t now, uint8_t missed)
{
    sky_menu_t *m = &w->menu;
    const sky_bench_t *b = &w->view;
    uint8_t old = m->page;
    uint8_t idle = b->app == SKY_APP_STANDBY && b->motor.state == SKY_BLDC_IDLE && !b->trial.active;
    uint8_t stationary=idle && b->motion.state==SKY_ODO_STATIONARY &&
        b->motion.ready && sky_fresh_ms(now,b->motion.t_us,SKY_AGE_CONTROL_MS);
    sky_survey_update_ex(&w->survey,&b->gps,now,idle,stationary);
    if (missed || b->app == SKY_APP_RUN)
    {
        m->armed = m->count = m->repeat_ms = 0;
    }
    uint8_t event = b->app == SKY_APP_RUN ? 0 : button(m, b->keys);
    if (old == UI_MENU)
    {
        if (event == SKY_KEY_DRIVE) { m->selected = (m->selected + UI_MAP - 1u) % UI_MAP; }
        if (event == SKY_KEY_LEFT) { m->selected = (m->selected + 1u) % UI_MAP; }
        if (event == SKY_KEY_RIGHT) { m->page = m->selected + 1u; }
        if (event == SKY_KEY_CALIBRATE) { m->page = UI_CAMERA; }
    }
    else if (event == SKY_KEY_CALIBRATE)
    {
        if (old == UI_MAP && w->survey.map.state == MAP_CONFIRM) { w->survey.map.state = MAP_IDLE; }
        if (old == UI_MAP && m->map_edit) { m->map_edit=0; return; }
        if (old == UI_SETUP && (m->timed_save == TIMED_DIRTY || m->timed_save == TIMED_SAVE_FAILED))
        {
            uint8_t ok = !missed && b->timed_enabled && b->app == SKY_APP_STANDBY &&
                         b->motor.state == SKY_BLDC_IDLE && sky_timed_valid(&m->timed) &&
                         sky_timed_save(sky_timed_pack(m->timed));
            m->timed_save = ok ? TIMED_SAVED : TIMED_SAVE_FAILED;
        }
        m->page = UI_MENU;
    }
    else if (old == UI_MAP && event && idle)
    {
        sky_map_t *map = &w->survey.map;
        static const sky_map_action_t actions[]={SKY_MAP_ENTRY,SKY_MAP_EXIT,SKY_MAP_DELETE,
            SKY_MAP_MOVE,SKY_MAP_ORIGIN,SKY_MAP_CLEAR};
        if (map->count && m->map_cursor>=map->count) { m->map_cursor=map->count-1u; }
        if (map->state==MAP_CONFIRM && event==SKY_KEY_RIGHT && m->map_edit==6u) {
            sky_survey_action(&w->survey,SKY_MAP_CLEAR,0,now);
            m->map_edit=m->map_cursor=0u;
        } else if (m->map_edit) {
            if (event==SKY_KEY_LEFT) {
                if (map->state==MAP_CONFIRM) { map->state=MAP_IDLE; }
                m->map_edit=m->map_edit%6u+1u;
            } else if (event==SKY_KEY_DRIVE && map->count) {
                m->map_cursor=(m->map_cursor+1u)%map->count;
            } else if (event==SKY_KEY_RIGHT && map->state!=MAP_COLLECT) {
                sky_map_action_t op=actions[m->map_edit-1u];
                if (op==SKY_MAP_CLEAR) { sky_survey_action(&w->survey,SKY_MAP_CONFIRM_CLEAR,0,now); }
                else if (op!=SKY_MAP_MOVE || m->map_cursor) {
                    if (sky_survey_edit(&w->survey,op,m->map_cursor,
                                        m->map_cursor ? m->map_cursor-1u : 0u,now) && op==SKY_MAP_MOVE) {
                        --m->map_cursor;
                    }
                }
            }
        } else if (event==SKY_KEY_RIGHT && map->state!=MAP_COLLECT) {
            m->map_edit=1u;
            m->map_cursor=0u;
        } else if (event==SKY_KEY_LEFT) {
            sky_survey_action(&w->survey,0,(map->selected+1u)%MARK_TYPES,now);
        } else if (event==SKY_KEY_DRIVE) {
            sky_survey_action(&w->survey,SKY_MAP_ADD,map->selected,now);
        }
    }
    else if (old == UI_CAMERA && event == SKY_KEY_RIGHT) { m->page = UI_VISION; }
    else if (old == UI_VISION && event) { sky_vision_key(w,event); }
    else if (old == UI_AUTO_SETUP)
    {
        if (b->app == SKY_APP_STANDBY && b->motor.state == SKY_BLDC_IDLE && !b->trial.active)
        {
            edit_trial(m, event);
        }
    }
    else if (old == UI_SETUP)
    {
        if (b->timed_enabled && b->app == SKY_APP_STANDBY && b->motor.state == SKY_BLDC_IDLE)
        {
            /* Only a debounced edit starts repeat. Page and drive keys remain single-shot. */
            if (event == SKY_KEY_DRIVE || event == SKY_KEY_LEFT) { m->repeat_ms = 450u; }
            else if (m->repeat_ms && --m->repeat_ms == 0u)
            {
                event = m->candidate;
                m->repeat_ms = 60u;
            }
            sky_timed_config_t *c = &m->timed;
            uint16_t *v[] = { &c->rpm, &c->ms, &c->start_pct, &c->max_pct, &c->timeout_ms };
            unsigned f = m->field % 5u;
            sky_timed_range_t range = sky_timed_range(c, f);
            uint16_t before = *v[f];
            if (event == SKY_KEY_RIGHT) { m->field = (uint8_t)((f + 1u) % 5u); }
            if (event == SKY_KEY_DRIVE && *v[f] < range.high) { *v[f] += range.step; }
            if (event == SKY_KEY_LEFT && *v[f] > range.low) { *v[f] -= range.step; }
            if (before != *v[f]) { m->timed_save = TIMED_DIRTY; }
        }
    }
    else if (old == UI_SENSORS && event == SKY_KEY_RIGHT) { ++w->out.calibration; }
    else if ((old == UI_CAMERA || old == UI_SENSORS) &&
             (event == SKY_KEY_DRIVE || event == SKY_KEY_LEFT))
    {
        m->page = old == UI_CAMERA ? UI_SENSORS : UI_CAMERA;
    }
    if (m->page != UI_CAMERA && m->page != UI_VISION) { w->tune.replay=0; }
    if (old != m->page) { ++m->generation; m->armed = 0; m->field = 0u; }
    w->out.map_origin = (sky_pose_origin_t){
        .lat_e7=w->survey.origin.lat,.lon_e7=w->survey.origin.lon,
        .generation=w->survey.origin_epoch,.valid=w->survey.origin_valid };
    m->map_origin_epoch=w->survey.origin_epoch;
    w->out.page = m->page;
    w->out.generation = m->generation;
    w->out.selected = m->selected;
    w->out.timed = m->timed;
    w->out.trial = m->trial;
    if (now - m->last_update >= 50000u || old != m->page)
    {
        publish(b, m, &w->tune, &w->survey.map, now);
        m->last_update = now;
    }
}
