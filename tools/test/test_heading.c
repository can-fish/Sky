#include "sky_test.h"
#include "code/estimator/sky_heading.h"
#include "code/estimator/sky_heading_config.h"
#include "code/common/sky_stamp.h"

static sky_heading_t h;
static sky_attitude_t att;
static sky_gps_t gps;
static uint32_t now;

static void update(void)
{
    sky_heading_update(&h, &att, &gps, now, 1u);
}

/* 按真实姿态节拍推进，在两次 IMU 采样之间重复轮询同一组输入。 */
static void travel(unsigned ms, int step_cdeg)
{
    for (unsigned i = 0; i < ms; ++i)
    {
        now += 1000u;
        if (i % 5u == 4u)
        {
            int yaw = att.yaw_cdeg + step_cdeg;
            if (yaw >= 18000) { yaw -= 36000; }
            if (yaw < -18000) { yaw += 36000; }
            att.yaw_cdeg = (int16_t)yaw;
            att.t_sample_us = now;
            ++att.seq;
        }
        update();
    }
}

static void start(int16_t yaw)
{
    now = UINT32_MAX - 950000u;
    h = (sky_heading_t){0};
    gps = (sky_gps_t){ .state = SKY_GPS_WAIT };
    att = (sky_attitude_t){ .valid = 1u, .yaw_ref = 1u, .seq = 1u, .t_sample_us = now, .yaw_cdeg = yaw };
    update();
    travel(300u, 0);
    CHECK(!h.valid && h.state == SKY_HEADING_WAIT, "relative yaw alone has no north reference");
}

static void position(uint16_t course, uint32_t speed)
{
    gps = (sky_gps_t){ .seq = gps.seq + 1u, .t_sample_us = now, .state = SKY_GPS_OK,
                       .have_rmc = 1u, .have_gga = 1u,
                       .fix = { .valid = 1u, .speed_valid = 1u, .course_valid = 1u,
                                .speed_mm_s = speed, .course_cdeg = course } };
}

static void course(uint16_t cdeg)
{
    position(cdeg, 2500u);
    update();
}

static void align(uint16_t cdeg)
{
    uint32_t before = h.updates;
    course(cdeg);
    travel(1000u, 0);
    CHECK(!h.valid && h.state == SKY_HEADING_ALIGN && h.updates == before, "one epoch cannot align twice");
    course(cdeg);
    CHECK(h.valid && h.state == SKY_HEADING_FUSED && h.heading_cdeg == cdeg && h.updates == before + 1u,
          "two consistent GPS fixes align");
}

static void test_wrap_and_drift(void)
{
    start(17900);
    course(35900u);
    travel(1000u, 0);
    course(100u);
    CHECK(h.valid && h.heading_cdeg == 0u && h.updates == 1u, "take short arc across true north and timer wrap");
    travel(1000u, 1);
    CHECK(h.heading_cdeg == 200u && att.yaw_cdeg == -17900, "relative yaw crosses 180 smoothly");
    course(0u);
    CHECK(h.heading_cdeg == 150u && att.yaw_cdeg == -17900, "one second correction on shortest arc");
    uint32_t t = h.last_course_us;
    travel(995u, 0);
    CHECK(h.heading_cdeg == 150u && h.updates == 2u && h.last_course_us == t, "one correction per GPS epoch");

    start(0);
    align(9000u);
    for (unsigned sec = 0u; sec < 60u; ++sec)
    {
        travel(1000u, 1); /* +2°/s 陀螺漂移，真实航向始终为正东 */
        course(9000u);
    }
    CHECK(att.yaw_cdeg == 12000 && h.heading_cdeg >= 9599u && h.heading_cdeg <= 9601u &&
          h.updates == 61u, "bounded error despite continuous gyro drift");
    printf("  60 s drift simulation: raw error %.2f deg, fused error %.2f deg\n",
           att.yaw_cdeg / 100.0, ((int)h.heading_cdeg - 9000) / 100.0);
    travel(1000u, 0);
    course(12000u);
    CHECK(h.heading_cdeg == 9900u, "correction limited to 3 deg per second");
    travel(100u, 0);
    course(12000u);
    CHECK(h.heading_cdeg == 9930u, "limit scales with GPS interval");
}

static void test_epochs(void)
{
    start(-1000);
    position(1234u, 2400u);
    gps.have_rmc = 0u;
    update();
    travel(100u, 5);
    CHECK(!h.valid && h.state == SKY_HEADING_WAIT, "GGA waits for RMC");
    gps.have_rmc = 1u;
    update();
    travel(900u, 0);
    position(1334u, 2400u);
    gps.have_gga = 0u;
    update();
    travel(35u, 0);
    CHECK(h.heading_cdeg == 1334u && h.last_course_us == gps.t_sample_us,
          "pair delayed RMC with first yaw and support RMC-only output");
    gps.have_gga = 1u;
    update();
    CHECK(h.updates == 1u, "late GGA does not apply a second correction");
    travel(200u, 0);
    position(3000u, 2400u);
    gps.have_gga = 0u;
    update();
    gps.state = SKY_GPS_NOFIX;
    gps.fix.valid = 0u;
    travel(50u, 0);
    CHECK(h.state == SKY_HEADING_COAST && h.updates == 1u, "paired no-fix vetoes RMC");
    position(3000u, 2400u);
    gps.have_rmc = 0u;
    travel(300u, 0);
    gps.have_rmc = 1u;
    update();
    CHECK(h.updates == 1u, "late course expires");
    position(3000u, 2400u);
    gps.fix.course_valid = 0u;
    update();
    CHECK(h.updates == 1u, "missing course never interpreted as north");
}

static void test_gates_and_expiry(void)
{
    start(0);
    course(18000u);
    travel(500u, 0);
    course(0u);
    CHECK(!h.valid && h.state == SKY_HEADING_ALIGN, "disagreeing first two fixes cannot initialize");
    travel(500u, 0);
    course(0u);
    travel(100u, 0);
    position(600u, SKY_HEADING_MIN_MM_S - 1u);
    update();
    CHECK(h.state == SKY_HEADING_COAST && h.valid && h.updates == 1u, "low speed keeps inertial estimate");
    travel(200u, 0);
    course(17900u);
    CHECK(h.updates == 1u && !h.heading_cdeg, "reject reversed course");
    travel(500u, 45);
    course(4000u);
    CHECK(h.updates == 1u && h.heading_cdeg == 4500u, "turn follows IMU without dragging in stale GPS");
    travel(300u, 0);
    CHECK(h.updates == 1u, "rejected turn epoch cannot be reused after settling");
    att.vertical_mg = 600;
    travel(5u, 0);
    att.vertical_mg = 0;
    travel(50u, 0);
    course(4000u);
    CHECK(h.updates == 1u, "impact holdoff");
    travel(300u, 0);
    position(4000u, 2000u);
    sky_heading_update(&h, &att, &gps, now, 0u);
    travel(300u, 0);
    CHECK(h.updates == 1u, "reverse direction blocks even plausible course");
    course(4500u);
    CHECK(h.state == SKY_HEADING_FUSED && h.updates == 2u, "new forward course recovers");
    travel(2000u, 1);
    CHECK(h.valid && h.state == SKY_HEADING_COAST && h.heading_cdeg == 4900u, "stale GPS, fresh IMU");
    travel(SKY_HEADING_COAST_MS - 2000u + 5u, 0);
    CHECK(!h.valid && h.state == SKY_HEADING_WAIT, "bound unaided propagation");
    align(21000u);
    ++att.yaw_ref;
    att.yaw_cdeg = 0;
    update();
    travel(400u, 0);
    CHECK(!h.valid && !h.updates && h.state == SKY_HEADING_WAIT, "S5 cannot reuse cached fixes");
    align(12345u);
    now += SKY_AGE_CONTROL_MS * 1000u + 1u;
    update();
    CHECK(!h.valid && h.state == SKY_HEADING_OFF, "stale attitude invalidates immediately");
    travel(300u, 0);
    CHECK(!h.valid && h.state == SKY_HEADING_WAIT, "IMU recovery needs a new reference");
    att.valid = 0u;
    course(12345u);
    CHECK(!h.valid && h.state == SKY_HEADING_OFF, "GPS alone must not publish a fused heading");
}

int main(void)
{
    puts("== V0.11 GPS/IMU heading alignment, correction, rejection and recovery ==");
    test_wrap_and_drift();
    test_epochs();
    test_gates_and_expiry();
    return sky_test_result();
}
