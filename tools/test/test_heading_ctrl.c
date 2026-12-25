#include "sky_test.h"
#include "code/control/sky_heading_ctrl.h"
#include "code/common/sky_stamp.h"
#include <math.h>
#include <stdlib.h>

static sky_heading_ctrl_t ctrl;
static sky_attitude_t att;
static sky_heading_t heading;
static sky_gps_t gps;
static sky_hctrl_input_t in;
static uint32_t now;

static void init(void)
{
    now = UINT32_MAX - 100000u;
    sky_heading_ctrl_init(&ctrl);
    CHECK(ctrl.enabled == SKY_HCTRL_ENABLED && ctrl.mode == SKY_HCTRL_MODE && !ctrl.request_pm,
          "load configuration without steering");
    ctrl.enabled = 1u;
    ctrl.mode = SKY_HCTRL_HOLD_CURRENT;
    sky_heading_ctrl_reset(&ctrl);
    att = (sky_attitude_t){ .valid = 1u, .yaw_ref = 1u };
    heading = (sky_heading_t){ .state = SKY_HEADING_FUSED, .valid = 1u, .yaw_ref = 1u };
    gps = (sky_gps_t){ .state = SKY_GPS_OK, .have_rmc = 1u,
                       .fix = { .valid = 1u, .course_valid = 1u, .speed_valid = 1u, .speed_mm_s = 2300u } };
    in = (sky_hctrl_input_t){ .att = &att, .heading = &heading, .gps = &gps,
                              .running = 1u, .drive_ready = 1u, .control_due = 1u };
}

static void sample(uint32_t dt_us, uint16_t cdeg, float rate)
{
    now += dt_us;
    heading.seq = ++att.seq;
    att.t_sample_us = heading.t_sample_us = now;
    att.yaw_rate_dps = rate;
    heading.heading_cdeg = cdeg;
    if (heading.state == SKY_HEADING_FUSED) { heading.last_course_us = gps.t_sample_us = now; }
    sky_heading_ctrl_step(&ctrl, &in, now);
}

static void test_pd(void)
{
    init();
    CHECK(sky_heading_ctrl_set_target(&ctrl, -100) == 35900u, "negative target");
    CHECK(sky_heading_ctrl_set_target(&ctrl, 72020) == 20u, "multiple turns");
    CHECK(sky_heading_ctrl_set_target(&ctrl, INT32_MIN) < 36000u, "signed lower bound");
    CHECK(sky_heading_ctrl_set_target(&ctrl, 36000) == 0u, "north");
    sample(10000u, 35900u, 0.0f);
    CHECK(ctrl.error_cdeg == 100 && !ctrl.request_pm && ctrl.state == SKY_HCTRL_AUTO, "north and deadband");
    sample(10000u, 35750u, 3.2f);
    CHECK(ctrl.error_cdeg == 250 && ctrl.p_pm == 38 && ctrl.d_pm == -5 &&
          ctrl.request_pm == 15 && ctrl.limited, "right PD and slew");
    sky_heading_ctrl_step(&ctrl, &in, now + 1000u);
    CHECK(ctrl.request_pm == 15, "duplicate sample never steps twice");
    sample(10000u, 35750u, 3.2f);
    sample(10000u, 35750u, 3.2f);
    CHECK(ctrl.request_pm == 33 && !ctrl.limited, "reach PD request without overshoot");
    sample(10000u, 250u, -3.2f);
    CHECK(ctrl.error_cdeg == -250 && ctrl.p_pm == -38 && ctrl.d_pm == 5 &&
          ctrl.request_pm == 18, "negative shortest arc, reverse slew");
    for (int i = 0; i < 30; ++i) { sample(10000u, 4500u, 0.0f); }
    CHECK(ctrl.request_pm == -300 && ctrl.limited, "maximum left");
    for (int i = 0; i < 50; ++i) { sample(10000u, 31500u, 0.0f); }
    CHECK(ctrl.request_pm == 300 && ctrl.limited, "maximum right");
    in.control_due = 0u;
    sample(1000u, 31499u, 0.0f);
    CHECK(!ctrl.request_pm && ctrl.reason == SKY_HCTRL_LARGE_ERROR, "large error immediately centers");
    in.control_due = 1u;
    sample(10000u, 200u, 0.0f);
    CHECK(!ctrl.request_pm && ctrl.state == SKY_HCTRL_INVALID, "no spontaneous retry");
    sky_heading_ctrl_set_nav_target(&ctrl, 300);
    sample(10000u, 200u, 0.0f);
    CHECK(ctrl.target_cdeg == 300u && ctrl.large_error && ctrl.reason == SKY_HCTRL_LARGE_ERROR &&
          !ctrl.request_pm, "a new GPS bearing cannot acknowledge a large error");
    sky_heading_ctrl_set_target(&ctrl, 18000);
    sample(10000u, 0u, 0.0f);
    CHECK(ctrl.error_cdeg == -18000 && !ctrl.request_pm, "ambiguous 180 degrees inhibited");
    sky_heading_ctrl_set_target(&ctrl, 400);
    sample(10000u, 0u, 0.0f);
    CHECK(ctrl.request_pm == 15, "new valid target allows controlled restart");
    in.hold = 1u;
    in.control_due = 0u;
    sample(1000u, 0u, 0.0f);
    CHECK(ctrl.reason == SKY_HCTRL_HOLD && !ctrl.request_pm && !ctrl.p_pm && !ctrl.d_pm,
          "navigation hold withdraws steering before the next control tick");
}

static void test_override(void)
{
    init();
    in.drive_ready = 0u;
    sample(10000u, 9000u, 0.0f);
    CHECK(!ctrl.target_valid && ctrl.state == SKY_HCTRL_WAIT, "do not lock without drive authorization");
    in.drive_ready = 1u;
    sample(10000u, 9500u, 0.0f);
    CHECK(ctrl.target_cdeg == 9500u && !ctrl.request_pm, "lock present heading");
    sample(10000u, 10000u, 0.0f);
    CHECK(ctrl.request_pm == -15 && ctrl.target_cdeg == 9500u, "hold, do not chase measurement");
    in.manual = 1u;
    in.control_due = 0u;
    sample(1000u, 10000u, 0.0f);
    CHECK(ctrl.state == SKY_HCTRL_MANUAL && !ctrl.request_pm && !ctrl.target_valid, "manual preemption");
    in.manual = 0u;
    sample(1000u, 11000u, 0.0f);
    in.control_due = 1u;
    sample(499000u, 11200u, 0.0f);
    CHECK(ctrl.reason == SKY_HCTRL_RELEASE && !ctrl.request_pm, "holdoff through time wrap");
    sample(1000u, 11300u, 0.0f);
    CHECK(ctrl.target_cdeg == 11300u && ctrl.state == SKY_HCTRL_AUTO, "relock after stable release");
    sky_heading_ctrl_set_target(&ctrl, 11500);
    in.manual = 1u;
    sample(10000u, 11000u, 0.0f);
    in.manual = 0u;
    sample(10000u, 11000u, 0.0f);
    sample(500000u, 11000u, 0.0f);
    CHECK(ctrl.target_cdeg == 11500u && ctrl.request_pm == 15, "fixed mode preserves target");
    in.running = 0u;
    sample(1000u, 11000u, 0.0f);
    CHECK(ctrl.state == SKY_HCTRL_OFF && !ctrl.request_pm && ctrl.target_cdeg == 11500u, "stop resets history");
    ctrl.enabled = 0u;
    in.running = 1u;
    sample(10000u, 11000u, 0.0f);
    CHECK(ctrl.state == SKY_HCTRL_OFF && !ctrl.request_pm, "disabled controller");
}

static void test_quality(void)
{
    init();
    sky_heading_ctrl_set_target(&ctrl, 9000);
    heading.state = SKY_HEADING_COAST;
    heading.last_course_us = now;
    sample(10000u, 8500u, 0.0f);
    CHECK(ctrl.state == SKY_HCTRL_WAIT, "no initial coast takeover");
    heading.state = SKY_HEADING_FUSED;
    gps.fix.speed_mm_s = 1199u;
    sample(10000u, 8500u, 0.0f);
    CHECK(ctrl.reason == SKY_HCTRL_LOW_SPEED, "low speed");
    gps.fix.speed_mm_s = 1200u;
    sample(10000u, 8500u, 0.0f);
    CHECK(ctrl.request_pm == 15, "minimum speed");
    heading.state = SKY_HEADING_COAST;
    gps = (sky_gps_t){ .state = SKY_GPS_STALE };
    for (int i = 0; i < 250; ++i) { sample(10000u, 8500u, 0.0f); }
    CHECK(ctrl.state == SKY_HCTRL_AUTO && ctrl.request_pm == 75, "coast limited from last correction");
    in.control_due = 0u;
    sample(1000u, 8500u, 0.0f);
    CHECK(ctrl.state == SKY_HCTRL_INVALID && ctrl.reason == SKY_HCTRL_COAST_TIMEOUT && !ctrl.request_pm,
          "timed out even when estimator still valid");
    init();
    sample(10000u, 8500u, 0.0f);
    sample(10000u, 8000u, 0.0f);
    sky_heading_ctrl_step(&ctrl, &in, now + SKY_AGE_CONTROL_MS * 1000u + 1u);
    CHECK(ctrl.reason == SKY_HCTRL_IMU_LOST && !ctrl.request_pm, "expired sample cancels steering");
    sample(30000u, 8000u, 0.0f);
    heading.t_sample_us -= 21000u;
    sky_heading_ctrl_step(&ctrl, &in, now);
    CHECK(!ctrl.request_pm && ctrl.reason == SKY_HCTRL_NO_HEADING, "stale fused heading");
    ++att.yaw_ref;
    heading.valid = 0u;
    sample(10000u, 8000u, 0.0f);
    CHECK(!ctrl.target_valid && !ctrl.request_pm, "new S5 reference clears HOLD");
    heading.valid = 1u;
    heading.yaw_ref = att.yaw_ref;
    sample(10000u, 18000u, 0.0f);
    CHECK(ctrl.target_cdeg == 18000u && !ctrl.request_pm, "align again without old steering");
    sample(10000u, 18200u, NAN);
    CHECK(ctrl.reason == SKY_HCTRL_IMU_LOST && !ctrl.request_pm, "bad rate");
}

/* 简化的地面横摆模型，角速度一阶响应，50 Hz 更新舵机。只检验闭环方向与收敛。 */
static void test_plant(double initial)
{
    init();
    sky_heading_ctrl_set_target(&ctrl, 0);
    double yaw = initial, rate = 0, servo = 0, max_tail = 0;
    for (unsigned i = 0; i < 600u; ++i)
    {
        long cdeg = lround(yaw * 100.0);
        sample(10000u, (uint16_t)(cdeg < 0 ? cdeg + 36000 : cdeg), (float)rate);
        if (!(i % 2u)) { servo = ctrl.request_pm; }
        rate += (0.10 * servo - rate) * 0.01 / 0.15;
        yaw += rate * 0.01;
        if (i >= 500u && fabs(yaw) > max_tail) { max_tail = fabs(yaw); }
    }
    printf("  yaw plant: start %+.1f deg, end %+.2f deg, final rate %+.2f deg/s\n", initial, yaw, rate);
    CHECK(ctrl.state == SKY_HCTRL_AUTO && max_tail < 1.1 && fabs(rate) < 0.1, "converges without oscillating");
}

int main(void)
{
    puts("== V0.13 heading PD, navigation target, arbitration, freshness and yaw plant ==");
    test_pd();
    test_override();
    test_quality();
    test_plant(25.0);
    test_plant(-25.0);
    return sky_test_result();
}
