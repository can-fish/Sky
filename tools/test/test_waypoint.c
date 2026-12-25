#include "sky_test.h"
#include "code/mission/sky_waypoint.h"
#include "code/mission/sky_waypoint_config.h"
#include "code/control/sky_heading_ctrl.h"
#include "code/estimator/sky_geo.h"
#include "code/common/sky_stamp.h"
#include <math.h>
#include <stdlib.h>

#define BASE_LAT 312353909
#define BASE_LON 1214942387
#define PI 3.14159265358979323846
#define MM_PER_UNIT 11.119492664455873
#define EAST_UNITS_PER_M (1000.0 / (MM_PER_UNIT * cos(BASE_LAT * 1e-7 * PI / 180.0)))

static sky_waypoint_t wp;
static sky_gps_t gps;
static sky_wp_input_t in;
static uint32_t now;

static int32_t lat_at(double north_m)
{
    return BASE_LAT + (int32_t)llround(north_m * 1000.0 / MM_PER_UNIT);
}

static int32_t lon_at(double east_m)
{
    return BASE_LON + (int32_t)llround(east_m * EAST_UNITS_PER_M);
}

static void tick(uint32_t ms)
{
    for (uint32_t i = 0u; i < ms; ++i)
    {
        now += 1000u;
        sky_waypoint_update(&wp, &in, now);
    }
}

/* 投递一帧新的有效定位，坐标为相对基准点的东北偏移，单位 m。默认按 1 Hz 间隔到达。 */
static void fix_after(uint32_t gap_ms, double north_m, double east_m)
{
    now += gap_ms * 1000u;
    gps = (sky_gps_t){ .state = SKY_GPS_OK, .seq = gps.seq + 1u, .t_sample_us = now, .have_rmc = 1u,
                       .fix = { .valid = 1u, .speed_valid = 1u, .course_valid = 1u, .speed_mm_s = 2000u,
                                .lat_e7 = lat_at(north_m), .lon_e7 = lon_at(east_m) } };
    sky_waypoint_update(&wp, &in, now);
}

static void fix(double north_m, double east_m)
{
    fix_after(1000u, north_m, east_m);
}

static void target(double north_m, double east_m)
{
    CHECK(sky_waypoint_set_target(&wp, lat_at(north_m), lon_at(east_m)), "accept in-range target");
}

static void begin(void)
{
    now = UINT32_MAX - 3000000u;  /* 覆盖 us 时钟回绕 */
    sky_waypoint_init(&wp, now);
    CHECK(wp.state == SKY_WP_OFF && wp.ready && wp.auto_allowed && !wp.stop_request && !wp.valid,
          "navigation disabled at boot");
    wp.enabled = 1u;
    gps = (sky_gps_t){ .state = SKY_GPS_WAIT };
    in = (sky_wp_input_t){ .gps = &gps };
    tick(1u);
    CHECK(wp.state == SKY_WP_WAIT_TARGET && !wp.ready && !wp.auto_allowed, "enabled without target waits");
}

/* 目标在正北 100 m，定位有效，已发车并建立航向。 */
static void navigating(void)
{
    begin();
    target(100.0, 0.0);
    fix(0.0, 0.0);
    CHECK(wp.state == SKY_WP_READY && wp.ready && !wp.auto_allowed, "valid fix makes target ready");
    in.running = 1u;
    tick(1u);
    CHECK(wp.state == SKY_WP_WAIT_HEADING && wp.auto_allowed && !wp.stop_request, "start phase");
    in.ctrl_state = SKY_HCTRL_AUTO;
    tick(1u);
    CHECK(wp.state == SKY_WP_NAVIGATING && wp.reason == SKY_WP_REASON_NONE && !wp.stop_request,
          "heading established");
}

static void test_no_target_blocks_start(void)
{
    begin();
    fix(0.0, 0.0);
    tick(5u);
    CHECK(wp.state == SKY_WP_WAIT_TARGET && !wp.ready && !wp.valid && wp.solutions == 0u,
          "no target keeps navigation idle despite a valid fix");
    in.running = 1u;
    tick(5u);
    CHECK(wp.state == SKY_WP_WAIT_TARGET && !wp.auto_allowed && !wp.stop_request,
          "no target never enters the start phase");
    in.running = 0u;
    CHECK(!sky_waypoint_set_target(&wp, 900000001, 0) && !sky_waypoint_set_target(&wp, 0, -1800000001) &&
          !wp.target.valid, "out-of-range coordinates rejected");
    CHECK(sky_waypoint_set_target(&wp, 0, 0) && wp.target.valid && wp.state == SKY_WP_WAIT_GPS,
          "origin is a legal target");
}

static void test_ready_and_bearing(void)
{
    begin();
    target(100.0, 0.0);
    CHECK(wp.state == SKY_WP_WAIT_GPS && !wp.ready && !wp.valid && !wp.target_fresh,
          "target without fix waits for GPS");
    tick(300u);
    CHECK(wp.state == SKY_WP_WAIT_GPS && wp.solutions == 0u, "no solution without a fix");
    fix(0.0, 0.0);
    CHECK(wp.state == SKY_WP_READY && wp.ready && wp.valid && !wp.auto_allowed && wp.solutions == 1u &&
          wp.geo.distance_mm > 99970u && wp.geo.distance_mm < 100030u && wp.geo.bearing_cdeg == 0u &&
          wp.target_fresh, "ready with distance and bearing");
    tick(300u);
    CHECK(wp.solutions == 1u && !wp.target_fresh, "repeated reads never solve twice");
    fix(20.0, 0.0);
    CHECK(wp.geo.distance_mm > 79970u && wp.geo.distance_mm < 80030u && wp.geo.bearing_cdeg == 0u,
          "distance follows the position");
    fix(0.0, -10.0);
    CHECK(wp.geo.bearing_cdeg > 565u && wp.geo.bearing_cdeg < 577u && wp.geo.distance_mm > 100400u,
          "bearing is the compass direction to the target");
    fix_after(0u, 0.0, 0.0);
    CHECK(wp.solutions == 3u, "fix within the 100 ms period is deferred");
    tick(110u);
    CHECK(wp.solutions == 4u && wp.geo.distance_mm > 99970u, "deferred fix solved with the latest position");
}

static void test_start_phase_limits(void)
{
    begin();
    target(100.0, 0.0);
    fix(0.0, 0.0);
    in.running = 1u;
    tick(1u);
    CHECK(wp.state == SKY_WP_WAIT_HEADING && wp.auto_allowed && !wp.stop_request,
          "S2 enters the start phase with steering centered");
    for (uint32_t i = 0u; i < SKY_WP_START_TIMEOUT_MS / 1000u - 1u; ++i)
    {
        fix(0.0, 0.0);
    }
    CHECK(wp.state == SKY_WP_WAIT_HEADING && !wp.stop_request, "still waiting before the limit");
    tick(1002u);
    CHECK(wp.state == SKY_WP_INVALID && wp.reason == SKY_WP_REASON_START_TIMEOUT && wp.stop_request &&
          !wp.auto_allowed && !wp.ready, "start timeout requests a stop");
    in.ctrl_state = SKY_HCTRL_AUTO;
    tick(5u);
    CHECK(wp.state == SKY_WP_INVALID && !wp.auto_allowed, "late heading cannot revive a timed-out start");

    begin();
    target(100.0, 0.0);
    fix(0.0, 0.0);
    in.running = 1u;
    tick(1u);
    fix(0.0, 10.0);
    CHECK(wp.state == SKY_WP_WAIT_HEADING, "ten metres of straight travel is allowed");
    fix(0.0, 10.0 + SKY_WP_START_MAX_TRAVEL_MM / 1000.0 + 1.0);
    CHECK(wp.state == SKY_WP_INVALID && wp.reason == SKY_WP_REASON_START_TRAVEL && wp.stop_request,
          "leaving the start area without a heading requests a stop");
}

static void test_arrival(void)
{
    navigating();
    fix(98.0, 0.0);
    CHECK(wp.state == SKY_WP_ARRIVE_CHECK && wp.reason == SKY_WP_REASON_ARRIVING && wp.stop_request &&
          !wp.auto_allowed && wp.arrive_count == 1u && !wp.arrived && !wp.target_fresh,
          "first fix inside the radius requests the stop immediately");
    tick(500u);
    CHECK(wp.arrive_count == 1u && !wp.arrived, "repeated reads cannot confirm arrival");
    fix(99.0, 0.0);
    CHECK(wp.arrive_count == 2u && wp.state == SKY_WP_ARRIVE_CHECK, "second independent fix");
    fix(99.5, 0.0);
    CHECK(wp.state == SKY_WP_ARRIVED && wp.arrived && wp.arrive_count == SKY_WP_CONFIRM_COUNT &&
          wp.reason == SKY_WP_REASON_ARRIVED && wp.stop_request, "third fix latches arrival");
    fix(98.5, 0.0);
    tick(2000u);
    CHECK(wp.state == SKY_WP_ARRIVED && wp.arrived && !wp.ready && !wp.auto_allowed,
          "arrived state is latched");

    begin();
    target(100.0, 0.0);
    fix(101.0, 0.0);
    CHECK(wp.state == SKY_WP_ARRIVE_CHECK && wp.arrive_count == 1u && !wp.ready,
          "standing inside the radius cannot start navigation");
    in.running = 1u;
    tick(5u);
    CHECK(wp.state == SKY_WP_ARRIVE_CHECK && !wp.auto_allowed, "no start phase from inside the radius");
}

static void test_hysteresis(void)
{
    navigating();
    fix(97.5, 0.0);
    CHECK(wp.state == SKY_WP_ARRIVE_CHECK && wp.arrive_count == 1u, "enter the arrival zone");
    fix(96.0, 0.0);
    CHECK(wp.state == SKY_WP_ARRIVE_CHECK && wp.arrive_count == 0u && wp.stop_request,
          "a fix between 3 m and 5 m keeps the stop and restarts confirmation");
    fix(97.5, 0.0);
    CHECK(wp.arrive_count == 1u, "confirmation counts only consecutive fixes inside 3 m");
    fix(94.5, 0.0);
    CHECK(wp.state == SKY_WP_INVALID && wp.reason == SKY_WP_REASON_LEFT_ZONE && wp.stop_request,
          "beyond the exit radius cancels the arrival");
    fix(90.0, 0.0);
    tick(500u);
    CHECK(wp.state == SKY_WP_INVALID && !wp.ready && wp.arrive_count == 0u,
          "drifting around does not re-arm the cancelled arrival");
    in.running = 0u;
    sky_waypoint_reset(&wp);
    tick(1u);
    CHECK(wp.state == SKY_WP_READY && wp.ready && !wp.arrived, "explicit re-authorization restores ready");

    navigating();
    fix(98.0, 0.0);
    fix(99.0, 0.0);
    fix(98.5, 0.0);
    CHECK(wp.state == SKY_WP_ARRIVED, "arrived before drifting");
    fix(94.0, 0.0);
    tick(3000u);
    CHECK(wp.state == SKY_WP_ARRIVED && wp.arrived, "drift beyond the exit radius keeps the arrival latched");
}

static void test_gps_loss(void)
{
    navigating();
    gps.state = SKY_GPS_STALE;
    tick(1u);
    CHECK(wp.state == SKY_WP_INVALID && wp.reason == SKY_WP_REASON_GPS_LOST && wp.stop_request &&
          !wp.auto_allowed && !wp.valid && !wp.geo.bearing_valid, "invalid fix withdraws the old solution");
    fix(50.0, 0.0);
    tick(100u);
    CHECK(wp.state == SKY_WP_INVALID && !wp.ready && !wp.target_fresh,
          "GPS recovery alone does not re-arm navigation");
    in.running = 0u;
    sky_waypoint_reset(&wp);
    tick(1u);
    CHECK(wp.state == SKY_WP_READY && wp.ready, "S2 acknowledgment re-arms after recovery");
    in.running = 1u;
    in.ctrl_state = SKY_HCTRL_WAIT;
    tick(1u);
    CHECK(wp.state == SKY_WP_WAIT_HEADING, "second S2 starts again");

    begin();
    target(100.0, 0.0);
    fix(0.0, 0.0);
    in.running = 1u;
    in.ctrl_state = SKY_HCTRL_AUTO;
    tick(2u);
    CHECK(wp.state == SKY_WP_NAVIGATING, "navigating before the fix ages out");
    tick(SKY_GPS_TIMEOUT_MS - 4u);
    CHECK(wp.state == SKY_WP_NAVIGATING, "fresh through the GPS timeout");
    tick(5u);
    CHECK(wp.state == SKY_WP_INVALID && wp.reason == SKY_WP_REASON_GPS_LOST && wp.stop_request,
          "fix age beyond the GPS timeout stops navigation");

    begin();
    target(100.0, 0.0);
    fix(0.0, 0.0);
    gps.fix.valid = 0u;
    tick(1u);
    CHECK(wp.state == SKY_WP_WAIT_GPS && !wp.ready, "lost fix while parked returns to waiting");
}

static void test_target_changes(void)
{
    begin();
    target(600.0, 0.0);
    fix(0.0, 0.0);
    CHECK(wp.state == SKY_WP_WAIT_TARGET && wp.reason == SKY_WP_REASON_TOO_FAR && !wp.ready && !wp.valid,
          "target beyond the navigation range cannot start");
    fix(599.0, 0.0);
    CHECK(wp.state == SKY_WP_ARRIVE_CHECK && !wp.ready, "first in-range fix can already be at the target");
    begin();
    target(600.0, 0.0);
    fix(0.0, 0.0);
    target(100.0, 0.0);
    tick(150u);
    CHECK(wp.state == SKY_WP_READY && wp.ready, "in-range target becomes ready without a new fix");
    in.running = 1u;
    in.ctrl_state = SKY_HCTRL_AUTO;
    tick(2u);
    CHECK(wp.state == SKY_WP_NAVIGATING, "navigating");
    target(100.0, 0.0);
    CHECK(wp.state == SKY_WP_NAVIGATING && !wp.stop_request, "identical command does not stop the run");
    sky_waypoint_clear_target(&wp);
    CHECK(wp.state == SKY_WP_INVALID && wp.reason == SKY_WP_REASON_TARGET_CLEARED && wp.stop_request &&
          !wp.auto_allowed && !wp.target.valid, "clearing the target while running requests a stop");
    tick(500u);
    CHECK(wp.state == SKY_WP_INVALID && wp.stop_request, "cleared target stays stopped");

    navigating();
    target(0.0, 100.0);
    CHECK(wp.state == SKY_WP_INVALID && wp.reason == SKY_WP_REASON_TARGET_CLEARED && wp.stop_request,
          "replacing the target while running requests a stop");
    navigating();
    wp.target.lat_e7 = lat_at(50.0);
    tick(1u);
    CHECK(wp.state == SKY_WP_INVALID && wp.reason == SKY_WP_REASON_TARGET_CLEARED && wp.stop_request &&
          wp.seen.lat_e7 == wp.target.lat_e7, "a target rewritten in memory is adopted once and stops the run");
}

static void test_heading_loss(void)
{
    static const struct { sky_hctrl_reason_t ctrl; sky_wp_reason_t nav; } causes[] = {
        { SKY_HCTRL_IMU_LOST, SKY_WP_REASON_IMU_LOST },
        { SKY_HCTRL_NO_HEADING, SKY_WP_REASON_NO_HEADING },
        { SKY_HCTRL_COAST_TIMEOUT, SKY_WP_REASON_COAST_TIMEOUT },
        { SKY_HCTRL_LOW_SPEED, SKY_WP_REASON_LOW_SPEED },
        { SKY_HCTRL_LARGE_ERROR, SKY_WP_REASON_LARGE_ERROR },
        { SKY_HCTRL_DRIVE, SKY_WP_REASON_HEADING_LOST },
        { SKY_HCTRL_HOLD, SKY_WP_REASON_HEADING_LOST }
    };
    for (unsigned i = 0u; i < sizeof(causes) / sizeof(causes[0]); ++i)
    {
        navigating();
        in.ctrl_state = SKY_HCTRL_INVALID;
        in.ctrl_reason = causes[i].ctrl;
        tick(1u);
        CHECKV(wp.state == SKY_WP_INVALID && wp.reason == causes[i].nav && wp.stop_request &&
               !wp.auto_allowed, "heading loss stops navigation", (long)i);
        in.ctrl_state = SKY_HCTRL_AUTO;
        in.ctrl_reason = SKY_HCTRL_NONE;
        tick(500u);
        CHECKV(wp.state == SKY_WP_INVALID && wp.stop_request, "heading recovery alone does not resume", (long)i);
    }
}

static void test_manual_and_s2(void)
{
    navigating();
    in.manual = 1u;
    tick(1u);
    CHECK(wp.state == SKY_WP_NAVIGATING && wp.reason == SKY_WP_REASON_MANUAL && wp.auto_allowed &&
          !wp.stop_request, "manual steering keeps the waypoint and the run");
    in.manual = 0u;
    tick(1u);
    CHECK(wp.reason == SKY_WP_REASON_NONE, "navigation resumes reporting after release");
    in.running = 0u;
    tick(1u);
    CHECK(wp.state == SKY_WP_READY && wp.ready && !wp.stop_request && !wp.auto_allowed,
          "S2 stop ends the run and waits for another start");
    in.running = 1u;
    in.ctrl_state = SKY_HCTRL_WAIT;
    tick(1u);
    CHECK(wp.state == SKY_WP_WAIT_HEADING, "restart repeats the limited start phase");
    in.manual = 1u;
    tick(1u);
    CHECK(wp.state == SKY_WP_WAIT_HEADING && !wp.stop_request, "manual steering is allowed during the start phase");
    in.manual = 0u;
    in.ctrl_state = SKY_HCTRL_AUTO;
    tick(1u);
    CHECK(wp.state == SKY_WP_NAVIGATING, "automatic navigation takes over after the start phase");
    in.manual = 1u;
    in.ctrl_state = SKY_HCTRL_MANUAL;
    tick(1u);
    in.manual = 0u;
    in.ctrl_state = SKY_HCTRL_WAIT;
    in.ctrl_reason = SKY_HCTRL_RELEASE;
    tick(1u);
    in.ctrl_reason = SKY_HCTRL_NO_HEADING;
    fix(0.0, 0.0);
    fix(0.0, 0.0);
    CHECK(wp.reason == SKY_WP_REASON_WAIT_HEADING && !wp.stop_request, "bounded wait after manual release");
    tick(SKY_HCTRL_COAST_MS - 2000u);
    CHECK(wp.state == SKY_WP_INVALID && wp.reason == SKY_WP_REASON_NO_HEADING && wp.stop_request,
          "position updates without heading cannot prolong the post-manual wait");
}

/* 二维车辆：航向闭环请求经一阶执行器转为横摆角速度，匀速行驶，停车即停。
 * GPS 按周期上报一段延迟之前的位置并叠加高斯噪声，融合航向取真值叠加小噪声。 */
#define SIM_STEP_MS 10u
#define SIM_HISTORY 400u

typedef struct { double north, east; } point_t;

static uint32_t random_state = 2463534242u;

static double unit_random(void)
{
    random_state = random_state * 1664525u + 1013904223u;
    return (double)(random_state >> 8) / 16777216.0;
}

static double gauss(void)
{
    double u = unit_random(), v = unit_random();
    if (u < 1e-12) { u = 1e-12; }
    return sqrt(-2.0 * log(u)) * cos(2.0 * PI * v);
}

static uint16_t compass(double cdeg)
{
    double wrapped = fmod(cdeg, 36000.0);
    if (wrapped < 0.0) { wrapped += 36000.0; }
    return (uint16_t)(llround(wrapped) % 36000);
}

static uint32_t drive(double target_north, double target_east, double heading_deg, double speed_mps,
                      double noise_m, uint32_t delay_ms, double *final_m, double *path_m,
                      double *max_error_deg, sky_wp_reason_t *final_reason)
{
    sky_waypoint_t nav;
    sky_gps_t g;
    sky_heading_ctrl_t ctrl;
    sky_attitude_t att = { .valid = 1u, .yaw_ref = 1u };
    sky_heading_t hdg = { .state = SKY_HEADING_FUSED, .valid = 1u, .yaw_ref = 1u };
    sky_wp_input_t nav_in;
    sky_hctrl_input_t ctl_in;
    static point_t history[SIM_HISTORY];
    double north = 0.0, east = 0.0, heading = heading_deg, rate = 0.0, servo = 0.0, path = 0.0;
    uint32_t t_ms, started = 0u, running = 0u;
    int32_t target_lat = lat_at(target_north), target_lon = lon_at(target_east);
    sky_geo_t geo;

    sky_waypoint_init(&nav, 0u);
    nav.enabled = 1u;
    sky_waypoint_set_target(&nav, target_lat, target_lon);
    sky_heading_ctrl_init(&ctrl);
    ctrl.enabled = 1u;
    g = (sky_gps_t){ .state = SKY_GPS_WAIT };

    for (t_ms = 0u; t_ms < 90000u && nav.state != SKY_WP_ARRIVED && nav.state != SKY_WP_INVALID; t_ms += SIM_STEP_MS)
    {
        uint32_t now_us = t_ms * 1000u;
        if (!(t_ms % 20u)) { servo = ctrl.request_pm; }
        rate += (0.10 * servo - rate) * (SIM_STEP_MS / 1000.0) / 0.15;
        heading += rate * SIM_STEP_MS / 1000.0;
        double v = running ? speed_mps : 0.0;
        north += v * cos(heading * PI / 180.0) * SIM_STEP_MS / 1000.0;
        east += v * sin(heading * PI / 180.0) * SIM_STEP_MS / 1000.0;
        path += v * SIM_STEP_MS / 1000.0;
        history[(t_ms / SIM_STEP_MS) % SIM_HISTORY] = (point_t){north, east};

        if (t_ms >= 1000u && !(t_ms % 1000u))
        {
            point_t p = history[((t_ms / SIM_STEP_MS) + SIM_HISTORY - delay_ms / SIM_STEP_MS) % SIM_HISTORY];
            g = (sky_gps_t){ .state = SKY_GPS_OK, .seq = g.seq + 1u, .t_sample_us = now_us, .have_rmc = 1u,
                             .fix = { .valid = 1u, .speed_valid = 1u, .course_valid = 1u,
                                      .speed_mm_s = (uint32_t)(v * 1000.0),
                                      .course_cdeg = compass(heading * 100.0),
                                      .lat_e7 = lat_at(p.north + gauss() * noise_m),
                                      .lon_e7 = lon_at(p.east + gauss() * noise_m) } };
        }
        att.seq = hdg.seq + 1u;
        att.t_sample_us = hdg.t_sample_us = now_us;
        att.yaw_rate_dps = (float)rate;
        hdg.seq = att.seq;
        hdg.last_course_us = g.t_sample_us;
        hdg.heading_cdeg = compass(heading * 100.0 + gauss() * 30.0);

        nav_in.gps = &g;
        nav_in.running = running;
        nav_in.ctrl_state = ctrl.state;
        nav_in.ctrl_reason = ctrl.reason;
        nav_in.manual = 0u;
        sky_waypoint_update(&nav, &nav_in, now_us);
        if (nav.target_fresh) { sky_heading_ctrl_set_nav_target(&ctrl, nav.geo.bearing_cdeg); }
        ctl_in.att = &att;
        ctl_in.heading = &hdg;
        ctl_in.gps = &g;
        ctl_in.running = running;
        ctl_in.drive_ready = running;
        ctl_in.manual = 0u;
        ctl_in.control_due = 1u;
        ctl_in.hold = !nav.auto_allowed;
        sky_heading_ctrl_step(&ctrl, &ctl_in, now_us);

        if (!started && t_ms >= 1000u && nav.ready)
        {
            started = 1u;
            running = 1u;
        }
        if (running && nav.stop_request) { running = 0u; }
        if (nav.state == SKY_WP_NAVIGATING || ctrl.reason == SKY_HCTRL_LARGE_ERROR)
        {
            if (abs(ctrl.error_cdeg) > *max_error_deg) { *max_error_deg = abs(ctrl.error_cdeg); }
        }
    }
    sky_geo_to_target(lat_at(north), lon_at(east), target_lat, target_lon, &geo);
    *final_m = geo.distance_mm / 1000.0;
    *path_m = path;
    printf("  t=%.2fs state=%s final=%.2fm path=%.1fm max_err=%.1fdeg\n", (double)t_ms / 1000.0,
           nav.state == SKY_WP_ARRIVED ? "ARRIVED" : nav.state == SKY_WP_INVALID ? "INVALID" : "other",
           *final_m, path, *max_error_deg / 100.0);
    *final_reason = nav.reason;
    return nav.state == SKY_WP_ARRIVED ? t_ms : (nav.state == SKY_WP_INVALID ? UINT32_MAX : 0u);
}

static void scenario(const char *name, double target_north, double target_east, double heading_deg,
                     double speed_mps, double noise_m, uint32_t delay_ms, double max_final_m,
                     sky_wp_reason_t expect_reason)
{
    double final_m = 0.0, path_m = 0.0, max_error = 0.0;
    sky_wp_reason_t reason = SKY_WP_REASON_NONE;
    double direct = sqrt(target_north * target_north + target_east * target_east);
    random_state = 2463534242u;
    printf("  %-26s", name);
    uint32_t ms = drive(target_north, target_east, heading_deg, speed_mps, noise_m, delay_ms,
                        &final_m, &path_m, &max_error, &reason);
    CHECKV(reason == expect_reason, "final navigation reason", (long)reason);
    if (expect_reason == SKY_WP_REASON_ARRIVED)
    {
        CHECKV(ms != 0u && ms != UINT32_MAX, "reached the waypoint", (long)final_m);
        CHECKV(final_m <= max_final_m, "stops near the target", (long)(final_m * 1000.0));
        CHECKV(path_m <= direct * 1.6 + 8.0, "no circling", (long)(path_m * 1000.0));
        CHECKV(max_error <= 4600.0, "never exceeds the large-error limit", (long)max_error);
    }
}

static void test_vehicle(void)
{
    puts("  scenarios:");
    scenario("ahead 40 m", 40.0, 0.0, 0.0, 2.0, 0.0, 0u, 3.2, SKY_WP_REASON_ARRIVED);
    scenario("left-front 30 deg", 34.64, -20.0, 0.0, 2.0, 0.5, 0u, 5.0, SKY_WP_REASON_ARRIVED);
    scenario("right-front 30 deg", 34.64, 20.0, 0.0, 2.0, 0.5, 0u, 5.0, SKY_WP_REASON_ARRIVED);
    scenario("ahead, heading +20 deg", 40.0, 0.0, 20.0, 2.0, 0.5, 0u, 5.0, SKY_WP_REASON_ARRIVED);
    scenario("ahead, heading -20 deg", 40.0, 0.0, -20.0, 2.0, 0.5, 0u, 5.0, SKY_WP_REASON_ARRIVED);
    scenario("noisy delayed GPS", 30.0, 10.0, 15.0, 1.5, 0.8, 500u, 6.0, SKY_WP_REASON_ARRIVED);

    /* 目标偏离车头 60°，超过 45° 保护：只允许直行起步，建立航向后立即停车，不自动掉头。 */
    double final_m = 0.0, path_m = 0.0, max_error = 0.0;
    sky_wp_reason_t reason = SKY_WP_REASON_NONE;
    random_state = 2463534242u;
    printf("  %-26s", "target 60 deg off the bow");
    drive(20.0, 34.64, 0.0, 2.0, 0.0, 0u, &final_m, &path_m, &max_error, &reason);
    CHECKV(reason == SKY_WP_REASON_LARGE_ERROR && max_error > 4500.0,
           "large heading error inhibits automatic steering", (long)max_error);
    CHECKV(path_m < 12.0, "stops after a short straight start", (long)(path_m * 1000.0));
}

int main(void)
{
    puts("== V0.13 waypoint state machine, arrival, re-authorization and 2-D vehicle ==");
    test_no_target_blocks_start();
    test_ready_and_bearing();
    test_start_phase_limits();
    test_arrival();
    test_hysteresis();
    test_gps_loss();
    test_target_changes();
    test_heading_loss();
    test_manual_and_s2();
    test_vehicle();
    return sky_test_result();
}
