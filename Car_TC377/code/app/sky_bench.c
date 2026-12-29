#include "code/app/sky_workers.h"
#include "code/common/sky_chassis.h"
#include "code/app/sky_trial_control.h"
#include "code/bsp/sky_key.h"
#include "code/common/sky_shared.h"
#include "code/services/sky_log.h"
#include "code/services/sky_periodic.h"
#include "code/services/sky_time.h"
#include "../../../Common/protocol/sky_driver_diag.h"

#define SAMPLE_US          1000u
#define DEBOUNCE_SAMPLES     20u
#define BENCH_FAULT_BASE  0x0100u

/* Only for a supervised, explicitly ground-only calibration run. No live
 * contact/slip source has been validated. Never enable for glide tests. */
#ifndef SKY_POSE_GROUND_TEST
#define SKY_POSE_GROUND_TEST 0
#endif
/* A schematic ratio is nominal, not evidence of rolling-scale calibration. */
#ifndef SKY_POSE_RATIO_CALIBRATED
#define SKY_POSE_RATIO_CALIBRATED 0
#endif
#ifndef SKY_VERIFIED_CONTACT_INPUT
#define SKY_VERIFIED_CONTACT_INPUT 0
#endif

static void report(sky_bench_t *bench, uint32_t now_us)
{
    ++bench->report_seq;
    bench->report_us = now_us;
    sky_telemetry_publish(&g_sky_links.telemetry, bench);
}

/* Latest CPU2 fix keeps its original measurement timestamp, including on repeated reads. */
static uint8_t read_aux(sky_bench_t *b, uint32_t now)
{
    sky_aux_data_t a;
    uint8_t previous = b->aux_fresh;
    /* Consume a publication only once. A stopped producer must stay stale
       even when the 32-bit STM microsecond counter wraps. */
    int have = (sky_load_acquire(&g_sky_links.aux.middle) & SKY_SNAPSHOT_NEW) &&
               sky_aux_read(&g_sky_links.aux, &a);
    if (have)
    {
        b->aux_us = a.time_us;
        /* CPU2 can publish while CPU0 is sampling inputs. */
        b->aux_fresh = sky_fresh_ms(now, b->aux_us, SKY_AGE_CONTROL_MS) ||
                       sky_age_us(b->aux_us, now) < 1000u;
    }
    else if (!sky_fresh_ms(now, b->aux_us, SKY_AGE_CONTROL_MS)) { b->aux_fresh = 0; }
    if (!b->aux_fresh)
    {
        b->gps = (sky_gps_t){ .state = SKY_GPS_STALE, .seq = b->gps.seq };
        return 0;
    }
    if (!have) { return 0; }
    b->gps = a.gps;
    b->map_origin = a.map_origin;
    if (!b->menu.enabled) { return 0; }
    uint8_t calibrate = previous && a.calibration != b->calibration_seen &&
                        b->menu.page == UI_SENSORS && a.page == UI_SENSORS;
    b->calibration_seen = a.calibration;
    if (b->app == SKY_APP_RUN)
    {
        /* Keep the authorized page and limits until the stop has executed. */
        if (a.page != b->menu.page || a.generation != b->menu.generation ||
            (b->trial.active && !sky_trial_equal(a.trial, b->menu.trial)))
        {
            b->press_pending = 1u;
            if (b->trial.active) { b->trial.result = TRIAL_LINK; }
            else { b->timer = TIMER_LINK; }
        }
        return 0u;
    }
    if (b->menu.page != a.page || !sky_trial_equal(a.trial, b->menu.trial))
    {
        b->menu.armed = b->menu.count = b->press_pending = 0;
        if (b->app == SKY_APP_STANDBY) { b->trial.result = TRIAL_READY; }
    }
    b->menu.trial = a.trial;
    if (!previous || b->menu.generation != a.generation)
    {
        b->menu.armed = b->menu.count = b->menu.manual = 0;
        b->steer_keys = (sky_steer_keys_t){0};
        if (b->app != SKY_APP_RUN) { b->press_pending = 0; }
    }
    b->menu.generation = a.generation;
    b->menu.page = a.page;
    b->menu.selected = a.selected;
    if (b->timed_enabled && b->app != SKY_APP_RUN) { b->menu.timed = a.timed; }
    return calibrate;
}

/* CPU0 never accepts a remote start. Verify live keys and CPU1 screen ack locally. */
static void drive_keys(sky_bench_t *b, uint32_t now, uint8_t missed, uint8_t *steer)
{
    sky_menu_t *m = &b->menu;
    uint8_t keys = b->keys;
    sky_panel_stamp_t ack;
    if (sky_panel_confirm_pending())
    {
        m->panel_fresh = 1;
    }
    uint8_t autonomous = m->page == UI_AUTO_TEST;
    if (!sky_panel_get_confirmation(&ack) || ack.page != m->page ||
        ack.generation != m->generation || sky_age_us(now, ack.time_us) >= 500000u ||
        (autonomous && b->app == SKY_APP_STANDBY && (!ack.trial_ready || b->trial.block != TRIAL_READY)) ||
        (autonomous ? !sky_trial_equal(ack.trial, m->trial) :
         !sky_timed_equal(ack.timed, m->timed)))
    {
        m->panel_fresh = 0;
    }
    uint8_t link = b->aux_fresh && m->panel_fresh &&
                   (autonomous || (m->page == UI_DRIVE && !b->ground_enabled));
    *steer = 0;
    if (b->app == SKY_APP_RUN)
    {
        m->running = 1;
        m->armed = m->manual = m->count = 0;
        if (!keys) { m->start_held = 0; }
        if (!link || (keys && (!m->start_held || keys != SKY_KEY_DRIVE)))
        {
            b->press_pending = 1;
            if (!link && b->trial.active) { b->trial.result = TRIAL_LINK; }
            else if (!link && b->timed_enabled) { b->timer = TIMER_LINK; }
        }
        return;
    }
    if (m->running)
    {
        m->running = m->start_held = m->armed = m->count = b->press_pending = 0;
    }
    if (!link || missed || (keys & (keys - 1u)))
    {
        b->press_pending = m->manual = m->armed = m->count = 0;
        return;
    }
    if (b->press_pending && keys && keys != SKY_KEY_DRIVE) { b->press_pending = 0; }
    if (keys != m->manual) { m->manual = 0; }
    if (keys != m->candidate) { m->candidate = keys; m->count = 0; }
    if (m->count < DEBOUNCE_SAMPLES && ++m->count == DEBOUNCE_SAMPLES)
    {
        if (!keys) { m->armed = 1; }
        else if (m->armed)
        {
            m->armed = 0;
            if (keys == SKY_KEY_DRIVE && (autonomous || !b->pwm_rearm || b->app != SKY_APP_STANDBY))
            { b->press_pending = m->start_held = 1; }
            else if (!autonomous && (keys == SKY_KEY_LEFT || keys == SKY_KEY_RIGHT))
            { m->manual = keys; }
        }
    }
    *steer = m->manual;
}

static void enter_fault(sky_bench_t *bench, uint32_t now_us)
{
    if (sky_trial_selected(bench)) { sky_trial_fault(bench); }
    else if (bench->timed_enabled) { bench->timer = TIMER_FAULT; }
    /* The first status pulse trips PI before a second pulse can confirm it.
     * Keep this tentative code for display only, never for PWM rearm. */
    bench->fault_driver_diag = (bench->gate.fault == SKY_FAULT_FB_LOST &&
                                bench->fault_loss == SKY_LOSS_STATUS)
        ? bench->feedback.diag_candidate : bench->feedback.driver_diag;
    bench->app = sky_app_step(bench->app, (sky_app_events_t){ .fault = 1u });
    bench->press_pending = 0u;
    bench->key_armed = 0u;
    bench->stable_samples = 0u;
    bench->steer_keys = (sky_steer_keys_t){0};
    sky_speed_reset(&bench->speed);
    sky_heading_ctrl_reset(&bench->heading_ctrl);
    sky_log_fault(SKY_CORE_CPU0, (uint16_t)(BENCH_FAULT_BASE + bench->gate.fault),
                  now_us, (uint32_t)bench->gate.fault);
}

/* 导航临时使用 FIXED 模式。退出时不把最后一个航点方位留给独立航向控制。 */
static void sync_navigation(sky_bench_t *bench)
{
    sky_heading_ctrl_t *c = &bench->heading_ctrl;
    uint8_t active = bench->waypoint.enabled != 0u;
    if (bench->nav_active == active) { return; }
    if (bench->app == SKY_APP_RUN) { bench->nav_switch_stop = 1u; }
    if (active)
    {
        bench->saved_ctrl_enabled = c->enabled;
        bench->saved_ctrl_mode = c->mode;
        bench->saved_target_cdeg = c->target_cdeg;
        c->enabled = 1u;
        c->mode = SKY_HCTRL_HOLD_CURRENT;
    }
    else
    {
        c->enabled = bench->saved_ctrl_enabled;
        c->mode = bench->saved_ctrl_mode;
        c->target_cdeg = bench->saved_target_cdeg;
    }
    sky_heading_ctrl_reset(c);
    bench->nav_active = active;
}

void sky_bench_init(sky_bench_t *bench)
{
    *bench = (sky_bench_t){ .app = SKY_APP_BOOT };
    bench->app = sky_app_step(bench->app, (sky_app_events_t){0});
    sky_key_init();
    sky_speed_init(&bench->speed);
    sky_odometry_reset(&bench->odometry, SKY_POSE_RATIO_CALIBRATED ? SKY_MOTOR_TURNS_PER_WHEEL : 0.0f);
    sky_heading_ctrl_init(&bench->heading_ctrl);
    sky_bldc_init(&bench->motor);
    if (bench->motor.state != SKY_BLDC_DISABLED)
    {
        sky_bldc_feedback_init(&bench->feedback);
        sky_servo_init(&bench->servo);
    }
#if SKY_Z129_MODE != SKY_Z129_OFF
    sky_steer_angle_init(&bench->angle);
#endif
    sky_imu_init(&bench->imu, sky_time_us());
    read_aux(bench, sky_time_us());
    uint32_t now_us = sky_time_us();
    sky_waypoint_init(&bench->waypoint, now_us);
    sync_navigation(bench);
    bench->sample_base_us = now_us;
    bench->control_base_us = now_us;
    bench->gate.cmd.t_publish_us = now_us;
    bench->gate.cmd.steer_us = SKY_SERVO_CENTER_US;
    sky_gate_check(&bench->gate, now_us, sky_time_ready(),
                   bench->motor.state != SKY_BLDC_DISABLED, bench->servo.ready, 0u);
    sky_gate_check_speed(&bench->gate, now_us, &bench->speed, &bench->feedback);
    if (bench->gate.fault != SKY_FAULT_NONE)
    {
        enter_fault(bench, now_us);
    }
    report(bench, now_us);
}

void sky_bench_enable_timer(sky_bench_t *b)
{
    b->timed_enabled = 1u;
    b->menu.timed = (sky_timed_config_t)SKY_TIMED_DEFAULT;
    sky_speed_set_target_rpm(&b->speed, b->menu.timed.rpm);
}

void sky_bench_enable_ground_run(sky_bench_t *bench, const sky_ground_run_config_t *cfg)
{
    bench->timed_enabled = 0u;
    bench->ground_config = *cfg;
    bench->ground_run = (sky_ground_run_t){0};
    bench->ground_enabled = 1u;
    if (!bench->menu.enabled)
    {
        bench->menu.trial = (sky_trial_config_t)SKY_TRIAL_DEFAULT;
        bench->menu.trial.mode = TRIAL_FULL;
    }
    bench->waypoint.enabled = 0u;
    sync_navigation(bench);
    bench->heading_ctrl.enabled = 0u;
    sky_speed_set_target_rpm(&bench->speed, 0);
}

/* 上电及每次有效按下后，先连续采到 20 次松开才允许下一次按下。 */
static uint8_t sample_button(uint8_t pressed, uint8_t *armed, uint8_t *samples)
{
    if (pressed != *armed)
    {
        *samples = 0u;
        return 0u;
    }
    if (++(*samples) >= DEBOUNCE_SAMPLES)
    {
        *samples = 0u;
        *armed = !pressed;
        return pressed;
    }
    return 0u;
}

/* 按住单键转向，松手即撤销请求。上电、双键冲突或停车后须先稳定松开。 */
static void sample_steering(sky_steer_keys_t *keys, uint8_t pressed)
{
    if (pressed == (SKY_KEY_LEFT | SKY_KEY_RIGHT) || (!keys->armed && pressed))
    {
        *keys = (sky_steer_keys_t){0};
        return;
    }
    if (pressed != keys->candidate)
    {
        keys->candidate = pressed;
        keys->samples = 0u;
        keys->request_pm = 0;
    }
    if (keys->samples < DEBOUNCE_SAMPLES && ++keys->samples == DEBOUNCE_SAMPLES)
    {
        if (!pressed)
        {
            keys->armed = 1u;
        }
        else
        {
            keys->request_pm = pressed == SKY_KEY_LEFT ? -SKY_STEER_FULL : SKY_STEER_FULL;
        }
    }
}

/* Only CPU0 authorizes a run. read_aux freezes this copy from start to stop. */
static void timed_control(sky_bench_t *b, sky_app_events_t *events, uint32_t now)
{
    const sky_timed_config_t *cfg = &b->menu.timed;
    uint8_t valid = sky_timed_valid(cfg) && cfg->rpm <= SKY_SPEED_MAX_RPM &&
                    cfg->max_pct * 10u <= SKY_BENCH_MAX_PM;
    uint8_t fast = b->feedback.valid && b->feedback.rpm > sky_timed_trip(cfg->rpm);
    if (b->app == SKY_APP_RUN)
    {
        if (!valid || b->speed.target_rpm != cfg->rpm) { b->timer = TIMER_FAULT; }
        else if (fast) { b->timer = TIMER_FAST; }
        else if (events->stop && b->timer != TIMER_LINK) { b->timer = TIMER_KEY; }
        else if (sky_age_us(now, b->timed_start_us) >= (uint32_t)cfg->ms * 1000u) { b->timer = TIMER_DONE; }
        if (b->timer != TIMER_RUN) { events->stop = 1u; }
        return;
    }
    sky_speed_set_target_rpm(&b->speed, valid ? cfg->rpm : 0u);
    if (events->start)
    {
        if (!valid || fast || b->pwm_rearm)
        {
            events->start = 0u;
            b->timer = fast ? TIMER_FAST : TIMER_FAULT;
            return;
        }
        b->speed.timed_start_pm = (uint16_t)(cfg->start_pct * 10u);
        b->speed.timed_max_pm = (uint16_t)(cfg->max_pct * 10u);
        b->speed.timed_timeout_ms = cfg->timeout_ms;
        b->timed_start_us = now;
        b->timer = TIMER_RUN;
    }
}

static uint8_t control_step(sky_bench_t *bench, uint32_t now_us, uint8_t steering)
{
    sky_gate_t *gate = &bench->gate;
    sky_app_events_t events = {0};
    uint8_t press = bench->press_pending;
    bench->press_pending = 0u;
    ++bench->control_cycles;

    events.ready = sky_time_ready() && bench->motor.state != SKY_BLDC_DISABLED && bench->servo.ready;
    sky_waypoint_t *wp = &bench->waypoint;
    if (sky_trial_selected(bench))
    {
        uint8_t action = steering ? bench->app == SKY_APP_RUN : press;
        sky_trial_control(bench, &events, action, now_us);
    }
    else
    {
        if (press && bench->app == SKY_APP_STANDBY && !wp->ready &&
            (wp->state == SKY_WP_ARRIVED || wp->state == SKY_WP_INVALID))
        {
            /* 待机时按 S2 确认到达或导航失效，本次按下只重新授权，不发车。 */
            sky_waypoint_reset(wp);
            press = 0u;
        }
        /* 导航停车请求与 S2 停车同级，都经应用状态机和安全仲裁执行。 */
        events.stop = bench->app == SKY_APP_RUN &&
                      (press || !bench->speed.target_rpm || wp->stop_request || bench->nav_switch_stop);
        bench->nav_switch_stop = 0u;
        events.start = press && bench->app == SKY_APP_STANDBY && bench->motor.state == SKY_BLDC_IDLE &&
                       bench->speed.target_rpm != 0u && wp->ready;
        if (bench->timed_enabled) { timed_control(bench, &events, now_us); }
    }
    if (events.start)
    {
        sky_gate_check_speed(gate, now_us, &bench->speed, &bench->feedback);
    }
    if (events.stop)
    {
        bench->steer_keys = (sky_steer_keys_t){0};
    }
    if (press && bench->app == SKY_APP_FAULT)
    {
        events.reset = sky_gate_acknowledge(gate, events.ready && bench->servo.pulse_us == SKY_SERVO_CENTER_US,
                                            bench->motor.duty_pm);
    }
    else if (press && bench->app == SKY_APP_FINISHED)
    {
        events.reset = bench->motor.state == SKY_BLDC_IDLE;
    }
    events.fault = gate->fault != SKY_FAULT_NONE;
    if (events.reset)
    {
        bench->timer = TIMER_IDLE;
        bench->trial.result = TRIAL_READY;
    }
    bench->app = sky_app_step(bench->app, events);
    if (bench->app == SKY_APP_RUN && !(bench->trial.active && bench->menu.trial.mode == TRIAL_STEER))
    {
        sky_speed_step(&bench->speed, now_us, bench->feedback.valid, bench->feedback.rpm,
                       bench->motor.duty_pm);
    }
    else if (bench->speed.mode != SKY_SPEED_OFF)
    {
        sky_speed_reset(&bench->speed);
    }
    return events.stop;
}

static void apply_outputs(sky_bench_t *bench, uint32_t now_us, sky_fault_t previous)
{
    sky_bldc_step(&bench->motor, now_us, &bench->gate);
    sky_servo_apply(&bench->servo, now_us, &bench->gate.cmd);
    if (previous == SKY_FAULT_NONE && bench->gate.fault != SKY_FAULT_NONE)
    {
        enter_fault(bench, now_us);
    }
    report(bench, now_us);
}

void sky_bench_poll(sky_bench_t *bench, uint32_t now_us)
{
    if (bench->gate.fault == SKY_FAULT_CLOCK)
    {
        /* 不能依赖失效时基来排空上电诊断。 */
        report(bench, now_us);
        return;
    }
    /* 两个 1 ms 节拍之间也推进 SPI，每次至多收发一个字节，不等外设。 */
    sky_imu660ra_poll(&bench->imu.device, now_us);
    uint32_t periods = sky_periodic_take(&bench->sample_base_us, now_us, SAMPLE_US);
    if (periods == 0u)
    {
        return;
    }

    if (periods > 1u)
    {
        bench->missed_samples += periods - 1u;
        bench->stable_samples = 0u;
        bench->cal_samples = 0u;
    }
    sky_fault_t previous = bench->gate.fault;
    sky_gate_check(&bench->gate, now_us, sky_time_ready(), bench->motor.state != SKY_BLDC_DISABLED,
                   bench->servo.ready, bench->motor.state == SKY_BLDC_STOPPING);
    /* 先更新测量，再判断闭环是否仍有授权。待机、滑行和故障期间继续上报。 */
    uint32_t prior_rpm = bench->feedback.rpm;
    sky_bldc_feedback_poll(&bench->feedback, now_us, periods);
    /* A confirmed timeout locks the receiver even after the CPU0 fault is
       acknowledged. Missing telemetry cannot clear that hardware interlock. */
    if (bench->feedback.driver_diag == DD_TIMEOUT) { bench->pwm_rearm = 1u; }
    if (bench->pwm_rearm && bench->feedback.driver_diag == DD_READY && bench->motor.state == SKY_BLDC_IDLE)
    {
        bench->pwm_rearm = 0u;
        if (bench->app == SKY_APP_STANDBY && bench->timer == TIMER_FAULT &&
            !bench->gate.fault) { bench->timer = TIMER_IDLE; }
    }
    if (bench->app == SKY_APP_RUN)
    {
        sky_gate_check_speed(&bench->gate, now_us, &bench->speed, &bench->feedback);
        if (previous == SKY_FAULT_NONE && bench->gate.fault == SKY_FAULT_FB_LOST)
        {
            bench->fault_loss = bench->feedback.loss;
            bench->fault_rpm = prior_rpm;
            bench->fault_pm = bench->motor.duty_pm;
        }
        /* Latch even a short excursion between the 10 ms control updates. */
        if (bench->trial.active && bench->feedback.valid && bench->feedback.rpm > bench->menu.trial.max_rpm)
        {
            bench->trial.result = TRIAL_FAST;
            sky_gate_ground_fault(&bench->gate, now_us);
        }
        else if (!bench->trial.active && bench->timed_enabled && bench->feedback.valid &&
                 bench->feedback.rpm > sky_timed_trip(bench->menu.timed.rpm))
        {
            bench->timer = TIMER_FAST;
        }
    }
    if (!sky_fresh_ms(now_us, bench->gate.cmd.t_publish_us, SKY_AGE_CONTROL_MS))
    {
        /* 待机或故障期间长时间停更，也不能重放旧的启动/确认事件。 */
        bench->press_pending = 0u;
    }
    bench->keys = sky_key_read();
    uint8_t s2 = (bench->keys & SKY_KEY_DRIVE) != 0u;
    uint8_t steering = bench->keys & (SKY_KEY_LEFT | SKY_KEY_RIGHT);
    uint8_t calibrate = 0u;
    calibrate = read_aux(bench, now_us);
    if (bench->menu.enabled)
    {
        drive_keys(bench, now_us, periods > 1u, &steering);
        s2 = (bench->menu.page == UI_DRIVE || bench->menu.page == UI_AUTO_TEST) && s2;
    }
    else
    {
        bench->press_pending |= sample_button(s2, &bench->key_armed, &bench->stable_samples);
        calibrate = sample_button((bench->keys & SKY_KEY_CALIBRATE) != 0u,
                                  &bench->cal_armed, &bench->cal_samples);
    }
    if (periods > 1u || bench->gate.fault != SKY_FAULT_NONE || bench->app == SKY_APP_FINISHED)
    {
        bench->steer_keys = (sky_steer_keys_t){0};
    }
    else
    {
        sample_steering(&bench->steer_keys, steering);
    }

    uint8_t allowed = periods == 1u && bench->app == SKY_APP_STANDBY &&
                      bench->motor.state == SKY_BLDC_IDLE && !s2 && !bench->press_pending &&
                      !steering && bench->servo.ready && bench->servo.pulse_us == SKY_SERVO_CENTER_US;
#if SKY_Z129_MODE != SKY_Z129_OFF
    /* 兼容旧的可选转角标定。增量编码器与 IMU 同时启用时陀螺仍可自动校零。 */
    sky_steer_angle_poll(&bench->angle, now_us, calibrate, allowed);
    calibrate = 0u;
#endif
    uint8_t can_align = allowed && !bench->feedback.valid && !bench->gate.fault;
    sky_imu_update(&bench->imu, SKY_IMU_ENABLED && calibrate, can_align);
    /* 先更新同拍观测，避免控制器在姿态失效时多用一次旧航向。 */
    sky_attitude_update(&bench->attitude, &bench->imu, now_us, can_align);
    uint8_t parked_request=bench->app==SKY_APP_STANDBY && bench->motor.state==SKY_BLDC_IDLE &&
        !bench->motor.duty_pm && !bench->trial.active && !s2;
    sky_motion_update(&bench->motion,&bench->imu,&bench->attitude,&bench->feedback,&bench->gps,
        parked_request,SKY_POSE_GROUND_TEST,SKY_VERIFIED_CONTACT_INPUT ? &bench->contact_hint : 0,now_us);
    sky_odometry_observe(&bench->odometry,&bench->feedback,&bench->attitude,now_us,bench->motion.state);
    /* 将当前驱动配置的预期转向视为车轮前行。无测速的手推试验按车头朝前处理。 */
    sky_motor_direction_t forward = SKY_SPEED_EXPECT_REVERSE ? SKY_DIR_REVERSE : SKY_DIR_FORWARD;
    uint8_t allow_course = bench->imu.cal != SKY_IMU_CAL_BUSY && bench->gate.fault != SKY_FAULT_DIRECTION &&
                           (!bench->feedback.valid || bench->feedback.direction == forward);
    sky_heading_update(&bench->heading, &bench->attitude, &bench->gps, now_us, allow_course);
    /* Telemetry only. Do not feed this unvalidated estimate into control. */
    sky_pose_update(&bench->pose,&bench->map_origin,&bench->gps,&bench->heading,
                    &bench->attitude,&bench->odometry,now_us);

    uint8_t due = sky_periodic_take(&bench->control_base_us, now_us, SKY_SPEED_PERIOD_US) != 0u;
    if (due && (bench->menu.enabled || bench->ground_enabled)) { sky_trial_observe(bench, now_us); }
    if (sky_trial_selected(bench))
    {
        if (due)
        {
            uint8_t stop = control_step(bench, now_us, steering);
            int16_t request = bench->app == SKY_APP_RUN ? bench->ground_run.steer_pm : 0;
            uint16_t drive = bench->trial.active && bench->menu.trial.mode != TRIAL_STEER ?
                             bench->speed.request_pm : 0u;
            sky_gate_publish(&bench->gate, now_us, bench->app, stop, drive, request);
        }
        apply_outputs(bench, now_us, previous);
        return;
    }

    /* 导航每 1 ms 检查定位、目标及航向闭环状态；新定位的方位角在航向闭环之前下发。 */
    uint8_t was_auto = bench->heading_ctrl.state == SKY_HCTRL_AUTO;
    sync_navigation(bench);
    sky_wp_input_t nav;
    nav.gps = &bench->gps;
    nav.ctrl_state = bench->heading_ctrl.state;
    nav.ctrl_reason = bench->heading_ctrl.reason;
    nav.running = bench->app == SKY_APP_RUN && !bench->gate.fault && !bench->nav_switch_stop;
    nav.manual = steering != 0u;
    sky_waypoint_update(&bench->waypoint, &nav, now_us);
    if (bench->waypoint.target_fresh)
    {
        sky_heading_ctrl_set_nav_target(&bench->heading_ctrl, bench->waypoint.geo.bearing_cdeg);
    }

    /* 1 ms 检查接管条件，10 ms 同步更新纵向 PI 和横向 PD，漏拍不补算。 */
    uint8_t stop = due ? control_step(bench, now_us, steering) : 0u;
    uint8_t running = bench->app == SKY_APP_RUN && !bench->gate.fault;
    if (due && bench->waypoint.enabled && nav.running != running)
    {
        /* 当拍同步启停，避免刚启动便换目标时仍按待机处理。相同定位不会重复解算。 */
        nav.running = running;
        sky_waypoint_update(&bench->waypoint, &nav, now_us);
    }
    sky_hctrl_input_t input;
    input.att = &bench->attitude;
    input.heading = &bench->heading;
    input.gps = &bench->gps;
    input.running = running;
    input.drive_ready = bench->steer_keys.armed && bench->speed.mode == SKY_SPEED_PI &&
                        bench->feedback.valid && bench->feedback.direction == forward;
    input.manual = steering != 0u;
    input.control_due = due;
    /* 导航未授权自动转向时撤销自动请求；导航关闭时始终授权。 */
    input.hold = !bench->waypoint.auto_allowed || bench->nav_switch_stop;
    sky_heading_ctrl_step(&bench->heading_ctrl, &input, now_us);
    if (due)
    {
        /* 两键冲突或单键消抖期间，自动已撤销，手动请求也为零。 */
        int16_t request = steering ? bench->steer_keys.request_pm : bench->heading_ctrl.request_pm;
        sky_gate_publish(&bench->gate, now_us, bench->app, stop, bench->speed.request_pm, request);
    }
    else if (was_auto && bench->heading_ctrl.state != SKY_HCTRL_AUTO)
    {
        sky_gate_center_steering(&bench->gate);
    }
    apply_outputs(bench, now_us, previous);
}
