#include "code/app/sky_workers.h"
#include "code/services/sky_debug.h"
#include "code/common/sky_shared.h"
#include "code/bsp/sky_dl1b.h"
#include "code/bsp/sky_uart.h"
#include "code/services/sky_periodic.h"
#include "code/services/sky_time.h"

#define REPORT_US 100000u
#define NAV_REPORT_US 500000u

static const char *const app_names[] = {"BOOT", "SELF_TEST", "STANDBY", "RUN", "FINISHED", "FAULT"};
static const char *const motor_names[] = {"DISABLED", "IDLE", "RAMP", "HOLD", "STOPPING"};
static const char *const fault_names[] = {"NONE", "CLOCK", "PWM_INIT", "TIMEOUT", "APP", "SERVO_INIT",
                                         "FB_INIT", "START_TIMEOUT", "FB_LOST", "DIRECTION", "GROUND_OBS"};
static const char *const speed_names[] = {"OFF", "START", "PI"};
static const char *const dir_names[] = {"UNK", "FWD", "REV"};
static const char *const fb_names[] = {"OFF", "WAIT", "SYNC", "OK", "STALE", "BAD", "GAP"};
static const char *const angle_names[] = {"OFF", "WAIT", "CHECK", "IO", "STALE", "NO_ZERO", "SCALE", "RANGE", "OK"};
static const char *const cal_names[] = {"IDLE", "BUSY", "DONE", "REJECT"};
static const char *const encoder_names[] = {"OFF", "SPI", "AB", "DIR"};
static const char *const imu_names[] = {"OFF", "BOOT", "WAIT", "OK", "STALE", "ID", "CONFIG", "IO"};
static const char *const imu_cal_names[] = {"WAIT", "AUTO", "BUSY", "DONE", "REJECT"};
static const char *const gps_names[] = {"OFF", "WAIT", "NOFIX", "OK", "STALE", "BAD", "IO"};
static const char *const heading_names[] = {"OFF", "WAIT", "ALIGN", "FUSED", "COAST"};
static const char *const hctrl_names[] = {"OFF", "WAIT", "AUTO", "MANUAL", "INVALID"};
static const char *const hreason_names[] = {"NONE", "DRIVE", "MANUAL", "RELEASE", "IMU_LOST",
                                            "NO_HEADING", "LOW_SPEED", "COAST_TIMEOUT", "LARGE_ERROR",
                                            "HOLD"};
static const char *const wp_names[] = {"OFF", "WAIT_TARGET", "WAIT_GPS", "READY", "WAIT_HEADING",
                                       "NAVIGATING", "ARRIVE_CHECK", "ARRIVED", "INVALID"};
static const char *const wp_reason_names[] = {"NONE", "DISABLED", "NO_TARGET", "TOO_FAR", "NO_GPS",
                                              "WAIT_START", "WAIT_HEADING", "MANUAL", "START_TIMEOUT",
                                              "START_TRAVEL", "GPS_LOST", "TARGET_CLEARED", "IMU_LOST",
                                              "NO_HEADING", "COAST_TIMEOUT", "LOW_SPEED", "LARGE_ERROR",
                                              "HEADING_LOST", "ARRIVING", "ARRIVED", "LEFT_ZONE"};
#define NAME(table, i) ((unsigned)(i) < sizeof(table) / sizeof((table)[0]) ? (table)[i] : "UNKNOWN")

static const char *steering_name(const sky_servo_t *servo)
{
    if (!servo->ready)
    {
        return "OFF";
    }
    if (servo->pulse_us == SKY_SERVO_CENTER_US)
    {
        return "CENTER";
    }
    return (servo->pulse_us < SKY_SERVO_CENTER_US) != SKY_SERVO_REVERSED ? "LEFT" : "RIGHT";
}

/* 定长缓冲区，不使用阻塞式 printf。末尾预留 CR LF。 */
static void append(sky_debug_t *d, const char *text)
{
    while (*text && d->length < sizeof(d->line) - 2u)
    {
        d->line[d->length++] = *text++;
    }
}

static void number(sky_debug_t *d, uint32_t value)
{
    char digits[11];
    unsigned pos = sizeof(digits) - 1u;
    digits[pos] = '\0';
    do
    {
        digits[--pos] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value);
    append(d, &digits[pos]);
}

static void report_front(sky_debug_t *d, uint32_t now)
{
#if SKY_DL1B_ENABLED
    static const char *const names[] = {"WAIT","OK","BUS","ID","BOOT","TIMEOUT","RANGE"};
    sky_dl1b_sample_t s = { .status = DL1B_WAIT };
    sky_front_get(&s);
    uint32_t age = now - s.front.t_capture_us;
    uint8_t stale = (s.status == DL1B_OK || s.status == DL1B_RANGE) && age > SKY_DL1B_MAX_AGE_US;
    append(d, " tof=");
    append(d, stale ? "STALE" : NAME(names, s.status));
    append(d, " front_mm=");
    if (s.front.valid && !stale && s.status == DL1B_OK) { number(d, s.front.distance_mm); }
    else { append(d, "NA"); }
    if (s.status == DL1B_TIMEOUT)
    {
        append(d, " tof_diag="); append(d, sky_dl1b_stage(s.timeout_stage));
        append(d, ","); number(d, s.polls);
        if (!s.regs_ok) { append(d, ",BUS"); }
        else
        {
            append(d, ","); number(d, s.mux);
            append(d, ","); number(d, s.gpio);
            append(d, ","); number(d, s.mode);
            append(d, ","); number(d, s.stream);
        }
    }
    if (!s.frame_history && !s.ready_count && !s.clear_state && !s.recovery && !s.reset_count) { return; }
    append(d, " tof_seq=");
    if (s.frame_history >= 2u) { number(d, s.prev_frame); } else { append(d, "NA"); }
    append(d, ",");
    if (s.frame_history) { number(d, s.current_frame); } else { append(d, "NA"); }
    append(d, " tof_dup="); number(d, s.duplicate_count);
    append(d, " tof_ready="); number(d, s.ready_count);
    append(d, " tof_clr="); append(d, sky_dl1b_clear_bit(s.clear_state));
    append(d, " tof_dt_us=");
    if (s.frame_interval_us) { number(d, s.frame_interval_us); } else { append(d, "NA"); }
    append(d, " tof_rec="); append(d, sky_dl1b_recovery(s.recovery));
    append(d, " tof_mode="); number(d, s.run_mode);
    append(d, " tof_raw="); number(d, s.raw_status);
    append(d, " tof_raw_mm=");
    if (s.frame_history) { number(d, s.raw_mm); } else { append(d, "NA"); }
    append(d, " tof_status=");
    if (s.frame_history) { number(d, s.status_byte); } else { append(d, "NA"); }
    append(d, " tof_rst="); number(d, s.reset_count);
    append(d, " tof_xs=");
    if (s.xs_held <= 1u) { number(d, s.xs_held); } else { append(d, "?"); }
    append(d, ",");
    if (s.xs_released <= 1u) { number(d, s.xs_released); } else { append(d, "?"); }
#else
    (void)now;
    append(d, " tof=OFF front_mm=NA");
#endif
}

static void signed_number(sky_debug_t *d, int32_t value)
{
    if (value < 0) { append(d, "-"); }
    number(d, value < 0 ? 0u - (uint32_t)value : (uint32_t)value);
}

static void degrees(sky_debug_t *d, int32_t cdeg, uint8_t valid)
{
    if (!valid) { append(d, "NA"); return; }
    if (cdeg < 0) { append(d, "-"); cdeg = -cdeg; }
    number(d, (uint32_t)cdeg / 100u);
    append(d, ".");
    number(d, (uint32_t)cdeg / 10u % 10u);
    number(d, (uint32_t)cdeg % 10u);
}

static void report_angle(sky_debug_t *d, const sky_steer_angle_t *angle)
{
    append(d, " enc="); append(d, encoder_names[SKY_Z129_MODE]);
    append(d, " raw=");
    if (angle->state >= SKY_ANGLE_NO_ZERO)
    {
        number(d, angle->raw);
    }
    else
    {
        append(d, "NA");
    }
    append(d, " zero=");
    if (angle->calibrated)
    {
        number(d, angle->zero);
    }
    else
    {
        append(d, "NA");
    }
    append(d, " angle_deg=");
    degrees(d, angle->angle_cdeg, angle->valid);
    append(d, " angle_valid="); number(d, angle->valid);
    append(d, " angle="); append(d, NAME(angle_names, angle->state));
    append(d, " cal="); append(d, NAME(cal_names, angle->cal));
}

static void vector3(sky_debug_t *d, const int32_t *v, uint8_t valid)
{
    if (!valid) { append(d, "NA"); return; }
    for (unsigned i = 0u; i < 3u; ++i)
    {
        if (i) { append(d, ","); }
        signed_number(d, v[i]);
    }
}

static void report_imu(sky_debug_t *d, const sky_imu_t *imu)
{
    append(d, " imu="); append(d, NAME(imu_names, imu->device.state));
    append(d, " imu_valid="); number(d, imu->valid);
    append(d, " imu_cal="); append(d, NAME(imu_cal_names, imu->cal));
    append(d, " gyro_zero="); number(d, imu->gyro_zero);
    append(d, " acc_zero="); number(d, imu->acc_zero);
    append(d, " imu_seq="); number(d, imu->seq);
    append(d, " acc_mg="); vector3(d, imu->acc_mg, imu->valid);
    append(d, " gyro_mdps="); vector3(d, imu->gyro_mdps, imu->valid);
    append(d, " acc_bias_mg="); vector3(d, imu->acc_bias_mg, imu->acc_zero);
    append(d, " gyro_bias_mdps="); vector3(d, imu->gyro_bias_mdps, imu->gyro_zero);
}

static void report_attitude(sky_debug_t *d, const sky_attitude_t *a)
{
    append(d, " att_valid="); number(d, a->valid);
    append(d, " yaw_ref="); number(d, a->yaw_ref);
    append(d, " roll_deg="); degrees(d, a->roll_cdeg, a->valid);
    append(d, " pitch_deg="); degrees(d, a->pitch_cdeg, a->valid);
    append(d, " yaw_deg="); degrees(d, a->yaw_cdeg, a->valid);
    append(d, " acc_w_pct="); number(d, a->acc_weight_pct);
    if (a->valid)
    {
        append(d, " lat_mg=");
        signed_number(d, a->lateral_mg);
        append(d, " bump_mg="); number(d, d->bump_mg);
    }
    else { append(d, " lat_mg=NA bump_mg=NA"); }
    d->bump_mg = 0u;
}

/* 保留小数前导零和南纬/西经负号，避免浮点 printf 的精度与开销。 */
static void fixed_decimal(sky_debug_t *d, int32_t value, uint32_t scale, uint8_t valid)
{
    if (!valid) { append(d, "NA"); return; }
    uint32_t mag = (uint32_t)value;
    if (value < 0) { append(d, "-"); mag = 0u - mag; }
    number(d, mag / scale);
    append(d, ".");
    while (scale > 1u)
    {
        scale /= 10u;
        number(d, mag / scale % 10u);
    }
}

static void report_gps(sky_debug_t *d, const sky_gps_t *gps, uint32_t now_us)
{
    const sky_gps_fix_t *f = &gps->fix;
    append(d, " gps="); append(d, NAME(gps_names, gps->state));
    append(d, " gps_valid="); number(d, f->valid);
    append(d, " lat_deg="); fixed_decimal(d, f->lat_e7, 10000000u, f->valid);
    append(d, " lon_deg="); fixed_decimal(d, f->lon_e7, 10000000u, f->valid);
    append(d, " sog_mps="); fixed_decimal(d, (int32_t)f->speed_mm_s, 1000u, f->speed_valid);
    append(d, " cog_deg="); degrees(d, f->course_cdeg, f->course_valid);
    append(d, " cog_valid="); number(d, f->course_valid);
    append(d, " gps_sat=");
    if (gps->have_gga) { number(d, f->satellites); } else { append(d, "NA"); }
    append(d, " gps_age_ms=");
    if (f->valid) { number(d, sky_age_us(now_us, gps->t_sample_us) / 1000u); } else { append(d, "NA"); }
    append(d, " gps_err="); number(d, gps->bad_frames + gps->io_errors);
}

static void report_heading(sky_debug_t *d, const sky_heading_t *h, uint32_t now_us)
{
    append(d, " hdg="); append(d, NAME(heading_names, h->state));
    append(d, " heading_deg="); degrees(d, h->heading_cdeg, h->valid);
    append(d, " heading_valid="); number(d, h->valid);
    append(d, " hdg_age_ms=");
    if (h->valid) { number(d, sky_age_us(now_us, h->last_course_us) / 1000u); }
    else { append(d, "NA"); }
    append(d, " hdg_n="); number(d, h->updates);
}

static void report_heading_ctrl(sky_debug_t *d, const sky_heading_ctrl_t *c,
                                const sky_attitude_t *a, const sky_servo_t *servo)
{
    const char *source = "CENTER";
    if (c->state == SKY_HCTRL_AUTO) { source = "AUTO"; }
    else if (servo->ready && servo->pulse_us != SKY_SERVO_CENTER_US) { source = "MANUAL"; }
    append(d, " hctrl="); append(d, NAME(hctrl_names, c->state));
    append(d, " hmode="); append(d, c->mode == SKY_HCTRL_FIXED ? "FIXED" : "HOLD");
    append(d, " target_heading_deg="); degrees(d, c->target_cdeg, c->target_valid);
    append(d, " heading_err_deg=");
    degrees(d, c->error_cdeg, c->state == SKY_HCTRL_AUTO || c->reason == SKY_HCTRL_LARGE_ERROR);
    append(d, " yaw_rate_dps=");
    float rate = a->yaw_rate_dps;
    if (a->valid && rate > -1950.0f && rate < 1950.0f)
    {
        degrees(d, (int32_t)(rate * 100.0f + (rate < 0.0f ? -0.5f : 0.5f)), 1u);
    }
    else { append(d, "NA"); }
    append(d, " heading_p_pm="); signed_number(d, c->p_pm);
    append(d, " heading_d_pm="); signed_number(d, c->d_pm);
    append(d, " auto_steer_pm="); signed_number(d, c->request_pm);
    append(d, " steer_src="); append(d, source);
    append(d, " heading_clip="); number(d, c->limited);
    append(d, " hreason="); append(d, NAME(hreason_names, c->reason));
}

static void report_load(sky_debug_t *d, uint32_t now_us);

/* 低频导航记录。主记录保持 10 Hz 控制诊断，导航详情在此按 2 Hz 或新定位合并输出。 */
static void report_nav(sky_debug_t *d, const sky_waypoint_t *wp, const sky_heading_t *h,
                       const sky_heading_ctrl_t *c, uint32_t now_us)
{
    append(d, "NAV t_us="); number(d, now_us);
    append(d, " nav="); append(d, NAME(wp_names, wp->state));
    append(d, " nav_en="); number(d, wp->enabled);
    append(d, " nav_valid="); number(d, wp->valid);
    append(d, " wp_lat="); fixed_decimal(d, wp->target.lat_e7, 10000000u, wp->target.valid);
    append(d, " wp_lon="); fixed_decimal(d, wp->target.lon_e7, 10000000u, wp->target.valid);
    append(d, " dist_m="); fixed_decimal(d, wp->valid ? (int32_t)wp->geo.distance_mm : 0, 1000u, wp->valid);
    append(d, " bearing_deg="); degrees(d, wp->geo.bearing_cdeg, wp->valid && wp->geo.bearing_valid);
    append(d, " heading_deg="); degrees(d, h->heading_cdeg, h->valid);
    append(d, " target_heading_deg="); degrees(d, c->target_cdeg, c->target_valid);
    append(d, " heading_err_deg=");
    degrees(d, c->error_cdeg, c->state == SKY_HCTRL_AUTO || c->reason == SKY_HCTRL_LARGE_ERROR);
    append(d, " auto_steer_pm="); signed_number(d, c->request_pm);
    append(d, " arrive_count="); number(d, wp->arrive_count);
    append(d, " arrived="); number(d, wp->arrived);
    append(d, " nav_reason="); append(d, NAME(wp_reason_names, wp->reason));
    append(d, " gps_rx="); append(d, SKY_GPS_RX == SKY_GPS_P10_6 ? "P10.6" : "P15.7");
    report_load(d, now_us);
}

static void report_load(sky_debug_t *d, uint32_t now_us)
{
    for (unsigned i = 0; i < 3u; ++i)
    {
        sky_load_sample_t load;
        append(d, " cpu"); number(d, i); append(d, "_pm=");
        if (sky_util_read(&g_sky_links.load[i], &load) &&
            sky_fresh_ms(now_us, load.time_us, 2500u))
        {
            number(d, load.busy_pm);
            append(d, " peak"); number(d, i); append(d, "_us="); number(d, load.peak_us);
        }
        else { append(d, "NA"); }
    }
}

void sky_debug_init(sky_debug_t *d)
{
    *d = (sky_debug_t){ .last_app = SKY_APP_BOOT, .nav_pending = 1u };
    d->ready = sky_uart_init();
    d->base_us = sky_time_us();
    d->nav_base_us = d->base_us;
}

static void flush(sky_debug_t *d)
{
    if (d->sent < d->length)
    {
        d->sent += sky_uart_try_write(d->line + d->sent, (uint16_t)(d->length - d->sent));
    }
}

/* Never re-stamp a frozen CPU0 control record. Finish partial lines first. */
void sky_debug_timeout(sky_debug_t *d, uint32_t now_us)
{
    if (!d->ready) { return; }
    if (d->sent == d->length && sky_periodic_take(&d->nav_base_us, now_us, NAV_REPORT_US))
    {
        d->sent = d->length = 0;
        append(d, "CORE t_us="); number(d, now_us);
        append(d, " cpu0_link=STALE");
        report_load(d, now_us);
        d->line[d->length++] = '\r';
        d->line[d->length++] = '\n';
    }
    flush(d);
}

void sky_debug_poll(sky_debug_t *d, uint32_t now_us, sky_app_state_t app,
                    const sky_gate_t *gate, const sky_bldc_t *motor,
                    const sky_bldc_feedback_t *fb, const sky_servo_t *servo,
                    const sky_speed_t *speed, const sky_steer_angle_t *angle,
                    const sky_imu_t *imu, const sky_attitude_t *att, const sky_gps_t *gps,
                    const sky_heading_t *heading, const sky_heading_ctrl_t *ctrl,
                    const sky_waypoint_t *wp, uint8_t keys, uint32_t missed)
{
    if (!d->ready)
    {
        return;
    }

    /* 新定位或导航状态变化时请求一条导航记录，发送前继续合并为最新状态。 */
    if (sky_periodic_take(&d->nav_base_us, now_us, NAV_REPORT_US) ||
        wp->solutions != d->last_nav_solve || wp->state != d->last_nav_state ||
        wp->reason != d->last_nav_reason)
    {
        d->nav_pending = 1u;
    }

    /* 串口只有约 10 Hz，保留两行之间短促颠簸的最大绝对值。 */
    if (!att->valid || d->last_yaw_ref != att->yaw_ref) { d->bump_mg = 0u; }
    if (att->valid && att->seq != d->peak_seq)
    {
        d->peak_seq = att->seq;
        int32_t z = att->vertical_mg;
        if (z < 0) { z = -z; }
        if (z > d->bump_mg) { d->bump_mg = (uint16_t)z; }
    }
    uint32_t periods = sky_periodic_take(&d->base_us, now_us, REPORT_US);
    if (periods || d->last_app != app || d->last_motor != motor->state ||
        d->last_fault != gate->fault || d->last_dir != fb->direction ||
        d->last_hctrl != ctrl->state || d->last_speed != speed->mode ||
        (ctrl->state != SKY_HCTRL_AUTO && d->last_steer_us != servo->pulse_us) ||
        d->last_target_rpm != speed->target_rpm || d->last_angle != angle->state ||
        d->last_cal != angle->cal || d->last_imu != imu->device.state || d->last_imu_cal != imu->cal ||
        d->last_att_valid != att->valid || d->last_yaw_ref != att->yaw_ref || d->last_gps != gps->state ||
        d->last_heading != heading->state || (!d->pending && !d->last_gps_speed_valid && gps->fix.speed_valid))
    {
        if (d->pending)
        {
            ++d->dropped;
        }
        d->pending = 1u;
        d->last_app = app;
        d->last_motor = motor->state;
        d->last_fault = gate->fault;
        d->last_dir = fb->direction;
        d->last_steer_us = servo->pulse_us;
        d->last_speed = speed->mode;
        d->last_target_rpm = speed->target_rpm;
        d->last_angle = angle->state;
        d->last_cal = angle->cal;
        d->last_imu = imu->device.state;
        d->last_imu_cal = imu->cal;
        d->last_att_valid = att->valid;
        d->last_yaw_ref = att->yaw_ref;
        d->last_gps = gps->state;
        d->last_heading = heading->state;
        d->last_hctrl = ctrl->state;
    }

    /* 部分发送的行必须发完。若 FIFO 一直满，尚未发出首字节的行可以换成最新观测。 */
    /* Longer records must not starve a navigation transition behind periodic
       diagnostics. Only yield between complete lines, never during a fault. */
    uint8_t nav_transition = d->nav_pending && wp->enabled && wp->state != d->last_nav_state &&
                             d->sent && d->sent == d->length && gate->fault == SKY_FAULT_NONE;
    if (d->pending && !nav_transition && (d->sent == d->length || !d->sent))
    {
        if (!d->sent && d->length) { ++d->dropped; }
        d->last_gps_speed_valid = gps->fix.speed_valid;
        d->pending = 0u;
        d->length = 0u;
        d->sent = 0u;
        append(d, "V0.13 t_us="); number(d, now_us);
        append(d, " app="); append(d, NAME(app_names, app));
        append(d, " motor="); append(d, NAME(motor_names, motor->state));
        append(d, " en="); number(d, gate->cmd.drive_mode);
        append(d, " target_pm="); number(d, (uint32_t)gate->cmd.drive_value);
        append(d, " duty_pm="); number(d, motor->duty_pm);
        append(d, " fault="); append(d, NAME(fault_names, gate->fault));
        append(d, " ctrl="); append(d, speed->decel_steps ? "DECEL" : NAME(speed_names, speed->mode));
        append(d, " target_rpm="); number(d, speed->target_rpm);
        append(d, " ref_rpm="); number(d, speed->ref_rpm);
        append(d, " speed_clip="); number(d, speed->limited || gate->limited);
        append(d, " rpm="); number(d, fb->rpm);
        append(d, " dir="); append(d, NAME(dir_names, fb->direction));
        append(d, " fb_valid="); number(d, fb->valid);
        append(d, " hz="); number(d, fb->frequency_hz);
        append(d, " fb="); append(d, NAME(fb_names, fb->state));
        append(d, " steer="); append(d, steering_name(servo));
        append(d, " steer_us="); number(d, servo->pulse_us);
        append(d, " steer_clip="); number(d, gate->steer_limited);
        append(d, " miss="); number(d, missed);
        append(d, " drop="); number(d, d->dropped);
        report_front(d, now_us);
        append(d, " keys=");
        for (unsigned bit = 0u; bit < 4u; ++bit)
        {
            append(d, (keys & (1u << bit)) ? "1" : "0");
        }
        report_angle(d, angle);
        report_imu(d, imu);
        report_attitude(d, att);
        report_gps(d, gps, now_us);
        report_heading(d, heading, now_us);
        report_heading_ctrl(d, ctrl, att, servo);
        d->line[d->length++] = '\r';
        d->line[d->length++] = '\n';
    }
    /* 保留待发的主记录。 */
    else if (d->nav_pending && d->sent == d->length)
    {
        d->nav_pending = 0u;
        d->last_nav_solve = wp->solutions;
        d->last_nav_state = wp->state;
        d->last_nav_reason = wp->reason;
        d->length = 0u;
        d->sent = 0u;
        report_nav(d, wp, heading, ctrl, now_us);
        d->line[d->length++] = '\r';
        d->line[d->length++] = '\n';
    }

    flush(d);
}
