#include "sky_test.h"
#include "code/common/sky_stamp.h"
#include "code/estimator/sky_ground.h"

static sky_ground_t ground;
static sky_gps_t gps;
static sky_heading_t heading;
static sky_wheel_obs_t wheel;
static sky_flow_obs_t flow;
static sky_ground_input_t input;
static uint32_t now;

static sky_ground_status_t update(void)
{
    return sky_ground_update(&ground, &input, now);
}

static void motion_sample(uint16_t cdeg)
{
    heading.heading_cdeg = cdeg;
    heading.t_sample_us = now;
    ++heading.seq;
    wheel.t_us = now;
    ++wheel.seq;
}

static sky_ground_status_t step(uint16_t cdeg)
{
    now += 5000u;
    motion_sample(cdeg);
    return update();
}

static void position(int32_t lat_e7, int32_t lon_e7)
{
    gps.state = SKY_GPS_OK;
    gps.fix.valid = 1u;
    gps.fix.lat_e7 = lat_e7;
    gps.fix.lon_e7 = lon_e7;
    gps.t_sample_us = now;
    ++gps.seq;
}

static void start(uint32_t time_us, uint16_t cdeg, int32_t speed_mm_s)
{
    now = time_us;
    gps = (sky_gps_t){ .state = SKY_GPS_WAIT };
    heading = (sky_heading_t){ .valid = 1u, .state = SKY_HEADING_FUSED, .yaw_ref = 1u };
    wheel = (sky_wheel_obs_t){ .valid = 1u, .speed_mm_s = speed_mm_s };
    flow = (sky_flow_obs_t){0};
    input = (sky_ground_input_t){ .gps = &gps, .heading = &heading, .wheel = &wheel,
                                  .grounded = 1u };
    CHECK(sky_ground_init(&ground, 0, 0), "zero latitude and longitude are a valid origin");
    motion_sample(cdeg);
}

static void test_fix_and_correction(void)
{
    start(100000u, 9000u, 2000);
    CHECK(update() == SKY_GROUND_WAIT_GPS && !(ground.fused.valid_mask & SKY_VALID_POS),
          "heading and speed cannot initialize position");
    now += 5000u;
    motion_sample(9000u);
    position(90, 90);
    CHECK(update() == SKY_GROUND_FIX && ground.corrections == 1u && ground.last_fix_us == gps.t_sample_us,
          "take first position directly and preserve its source time");
    CHECK(ground.fused.x_mm == 1001 && ground.fused.y_mm == 1001 && ground.fused.heading_mrad == 1571 &&
          ground.fused.v_mm_s == 2000 && ground.fused.t_us == now &&
          ground.fused.valid_mask == (SKY_VALID_POS | SKY_VALID_HEADING | SKY_VALID_SPEED),
          "publish east, north, heading and speed in their documented units");
    uint32_t first_fix_time = ground.last_fix_us;
    CHECK(step(9000u) == SKY_GROUND_PREDICT && ground.fused.x_mm == 1011 && ground.fused.y_mm == 1001,
          "unchanged GPS allows eastward dead reckoning");
    CHECK(ground.last_fix_us == first_fix_time && ground.corrections == 1u,
          "prediction does not renew GPS freshness");

    now += 5000u;
    motion_sample(9000u);
    position(90, 180); /* GPS east = 2002 mm, prediction = 1021 mm, corrected east = 1266 mm. */
    CHECK(update() == SKY_GROUND_FIX && ground.corrections == 2u, "accept a new GPS sequence once");
    CHECKV(ground.fused.x_mm >= 1265 && ground.fused.x_mm <= 1267, "apply one quarter of residual", ground.fused.x_mm);
    int32_t east = ground.fused.x_mm;
    uint32_t second_fix_time = ground.last_fix_us;
    CHECK(step(9000u) == SKY_GROUND_PREDICT && ground.fused.x_mm == east + 10 && ground.corrections == 2u &&
          ground.last_fix_us == second_fix_time, "same GPS epoch does not correct the estimate again");
    uint32_t fused_seq = ground.fused.seq;
    update();
    CHECK(ground.fused.seq == fused_seq && ground.fused.x_mm == east + 10 && ground.corrections == 2u,
          "identical motion and GPS inputs cannot republish or advance the estimate");
}

static void test_north_and_clock_wrap(void)
{
    start(UINT32_MAX - 2499u, 35000u, 20000);
    heading.seq = UINT32_MAX;
    wheel.seq = UINT32_MAX;
    gps.seq = UINT32_MAX - 1u;
    position(0, 0);
    CHECK(update() == SKY_GROUND_FIX, "initialize shortly before clock wrap");
    uint32_t fix_time = ground.last_fix_us;
    heading.state = SKY_HEADING_COAST;
    CHECK(step(1000u) == SKY_GROUND_PREDICT && now == 2500u && ground.fused.t_us == now,
          "valid coasting heading and wheel timestamps cross u32 wrap");
    CHECK(ground.fused.x_mm == 0 && ground.fused.y_mm == 100 && ground.last_fix_us == fix_time,
          "350 to 10 degree midpoint points north");
    now += 5000u;
    motion_sample(35000u);
    position(18, 0);
    CHECK(update() == SKY_GROUND_FIX && ground.corrections == 2u && gps.seq == 0u,
          "accept new GPS sequence after sequence wrap");
    CHECK(ground.fused.x_mm == 0 && ground.fused.y_mm == 200, "10 to 350 degree midpoint also points north");
}

static void check_discontinuity(sky_ground_status_t status, const char *message)
{
    uint32_t corrections = ground.corrections;
    uint32_t fix_time = ground.last_fix_us;
    CHECK(update() == status && !ground.fused.valid_mask, message);
    CHECK(ground.corrections == corrections && ground.last_fix_us == fix_time,
          "invalid ground interval cannot renew a fix");

    heading.valid = 1u;
    wheel.valid = 1u;
    wheel.slip = 0u;
    wheel.speed_mm_s = 1000;
    input.grounded = 1u;
    CHECK(step(0u) == SKY_GROUND_WAIT_GPS && !(ground.fused.valid_mask & SKY_VALID_POS),
          "restored motion observations still need a new GPS epoch");
    now += 5000u;
    motion_sample(0u);
    position(90, 0);
    CHECK(update() == SKY_GROUND_FIX && ground.corrections == corrections + 1u && ground.fused.y_mm == 1001,
          "reinitialize with a fresh position after motion discontinuity");
}

static void test_motion_gates(void)
{
    start(100000u, 0u, 1000);
    position(0, 0);
    CHECK(update() == SKY_GROUND_FIX, "initialize before checking motion gates");

    now += 5000u;
    motion_sample(0u);
    wheel.valid = 0u;
    check_discontinuity(SKY_GROUND_NO_WHEEL, "invalid wheel observation clears fused validity");

    now += (SKY_GROUND_WHEEL_MS + 1u) * 1000u;
    heading.t_sample_us = now;
    ++heading.seq;
    check_discontinuity(SKY_GROUND_NO_WHEEL, "stale wheel observation clears fused validity");

    now += 5000u;
    motion_sample(0u);
    wheel.slip = 1u;
    check_discontinuity(SKY_GROUND_NO_WHEEL, "wheel slip disables ground propagation");

    now += 5000u;
    motion_sample(0u);
    wheel.speed_mm_s = -1000;
    check_discontinuity(SKY_GROUND_NO_WHEEL, "reverse wheel speed disables forward propagation");

    now += 5000u;
    motion_sample(0u);
    heading.valid = 0u;
    check_discontinuity(SKY_GROUND_NO_HEADING, "invalid attitude-derived heading disables propagation");

    now += (SKY_AGE_CONTROL_MS + 1u) * 1000u;
    wheel.t_us = now;
    ++wheel.seq;
    check_discontinuity(SKY_GROUND_NO_HEADING, "stale attitude-derived heading disables propagation");

    now += 5000u;
    motion_sample(0u);
    input.grounded = 0u;
    check_discontinuity(SKY_GROUND_NO_CONTACT, "airborne or unknown contact disables propagation");
}

static void test_slow_wheel_sampling(void)
{
    start(100000u, 0u, 1000);
    CHECK(update() == SKY_GROUND_WAIT_GPS, "wait for GPS with a valid wheel observation");
    now += 5000u;
    heading.t_sample_us = now;
    ++heading.seq;
    position(0, 0);
    CHECK(update() == SKY_GROUND_FIX, "a slower wheel sample can initialize on the next heading frame");

    now += 5000u;
    heading.t_sample_us = now;
    ++heading.seq;
    CHECK(update() == SKY_GROUND_PREDICT && ground.fused.y_mm == 5,
          "hold the original wheel speed while its sample is fresh");

    now += 5000u;
    heading.t_sample_us = now;
    ++heading.seq;
    wheel.t_us = now;
    CHECK(update() == SKY_GROUND_NO_WHEEL && !ground.fused.valid_mask,
          "a repeated wheel sequence cannot replace its original timestamp");
}

static void test_fix_received_airborne(void)
{
    start(100000u, 0u, 1000);
    position(0, 0);
    CHECK(update() == SKY_GROUND_FIX, "initialize before takeoff");

    now += 5000u;
    motion_sample(0u);
    position(90, 0);
    input.grounded = 0u;
    CHECK(update() == SKY_GROUND_NO_CONTACT, "airborne GPS cannot correct the ground estimate");

    input.grounded = 1u;
    CHECK(step(0u) == SKY_GROUND_WAIT_GPS && ground.corrections == 1u &&
          !(ground.fused.valid_mask & SKY_VALID_POS), "pre-landing GPS cannot acquire on contact recovery");

    now += 5000u;
    motion_sample(0u);
    position(90, 0);
    CHECK(update() == SKY_GROUND_FIX && ground.corrections == 2u && ground.fused.y_mm == 1001,
          "first new GPS fix after contact recovery restores positioning");
}

static void test_jump_and_reacquisition(void)
{
    start(100000u, 0u, 1000);
    position(0, 0);
    CHECK(update() == SKY_GROUND_FIX, "initialize before jump");
    uint32_t fix_time = ground.last_fix_us;

    now += 5000u;
    motion_sample(0u);
    position(1000, 0);
    CHECK(update() == SKY_GROUND_PREDICT && ground.rejected == 1u && ground.corrections == 1u &&
          ground.fused.y_mm == 5 && ground.last_fix_us == fix_time, "reject an implausible position jump");
    while (sky_age_us(now, fix_time) < SKY_GROUND_COAST_MS * 1000u)
    {
        step(0u);
    }
    CHECK(ground.status == SKY_GROUND_PREDICT && (ground.fused.valid_mask & SKY_VALID_POS) &&
          ground.rejected == 1u && ground.last_fix_us == fix_time,
          "predict through the coast limit without reusing a rejected epoch");
    CHECK(step(0u) == SKY_GROUND_LOST && !(ground.fused.valid_mask & SKY_VALID_POS),
          "expire the position when coast limit is exceeded");

    now += 5000u;
    motion_sample(0u);
    position(1000, 0);
    gps.t_sample_us = now - (SKY_GROUND_GPS_MS + 1u) * 1000u;
    update();
    CHECK(!(ground.fused.valid_mask & SKY_VALID_POS) && ground.corrections == 1u,
          "stale fixes cannot reacquire position");

    now += 5000u;
    motion_sample(0u);
    position(1000, 0);
    gps.t_sample_us -= 3000u; /* 补偿 3 ms 接收延迟，相当于沿北向再走 3 mm。 */
    CHECK(update() == SKY_GROUND_FIX && ground.corrections == 2u && ground.fused.y_mm == 11122 &&
          ground.last_fix_us == gps.t_sample_us && ground.fused.t_us == now,
          "reacquire at a fresh fix using the original field origin and GPS timestamp");
}

static void test_repeated_and_delayed_inputs(void)
{
    start(100000u, 0u, 50);
    position(0, 0);
    gps.seq = 5u;
    CHECK(update() == SKY_GROUND_FIX, "initialize slower-than-one-mm-per-frame test");
    uint32_t seq = ground.fused.seq;
    CHECK(update() == SKY_GROUND_FIX && ground.fused.seq == seq,
          "polling the same heading cannot issue a new snapshot");
    gps.seq = 4u;
    gps.fix.lat_e7 = 90;
    for (unsigned i = 0u; i < 20u; ++i) { step(0u); }
    CHECK(ground.fused.y_mm == 5 && ground.corrections == 1u,
          "preserve fractional motion and reject reordered GPS");
    gps.seq = 6u;
    gps.t_sample_us = now + 10000u;
    CHECK(step(0u) == SKY_GROUND_PREDICT && ground.corrections == 1u,
          "do not consume GPS newer than current IMU");
    CHECK(step(0u) == SKY_GROUND_FIX && ground.corrections == 2u,
          "accept it once when clocks align");
    ++heading.yaw_ref;
    CHECK(step(0u) == SKY_GROUND_NO_HEADING && !ground.fused.valid_mask,
          "do not integrate across IMU recalibration");
    CHECK(!sky_ground_init(&ground, 900000001, 0) && update() == SKY_GROUND_OFF &&
          !ground.fused.valid_mask, "invalid field origin clears previous position");
}

static void test_expiry_with_repeated_heading(void)
{
    start(100000u, 0u, 0);
    position(0, 0);
    CHECK(update() == SKY_GROUND_FIX, "stationary position initialization");
    input.gps = NULL;
    for (unsigned i = 0u; i < SKY_GROUND_COAST_MS / 5u; ++i) { step(0u); }
    CHECK(ground.fused.valid_mask && !ground.fused.y_mm, "stationary at coast deadline");
    ++now;
    CHECK(update() == SKY_GROUND_LOST && !ground.fused.valid_mask,
          "even a repeated heading must expire an old absolute fix");
}

static void test_flow_reserved(void)
{
    start(100000u, 0u, 1000);
    position(0, 0);
    CHECK(update() == SKY_GROUND_FIX, "ground fusion works without optical flow");
    flow = (sky_flow_obs_t){ .seq = 1u, .t_us = now + 5000u, .forward_mm_s = 29000, .right_mm_s = 21000,
                             .valid = 1u, .quality = 100u, .scale_valid = 1u };
    input.flow = &flow;
    CHECK(step(0u) == SKY_GROUND_PREDICT && ground.fused.x_mm == 0 && ground.fused.y_mm == 5 &&
          ground.fused.v_mm_s == 1000, "reserved optical flow cannot affect grounded propagation");
    input.wheel = NULL;
    flow.t_us = now + 5000u;
    ++flow.seq;
    CHECK(step(0u) == SKY_GROUND_NO_WHEEL && !ground.fused.valid_mask,
          "reserved optical flow cannot replace wheel speed");
}

int main(void)
{
    puts("== V0.16 ground position fusion ==");
    test_fix_and_correction();
    test_north_and_clock_wrap();
    test_motion_gates();
    test_slow_wheel_sampling();
    test_fix_received_airborne();
    test_jump_and_reacquisition();
    test_repeated_and_delayed_inputs();
    test_expiry_with_repeated_heading();
    test_flow_reserved();
    return sky_test_result();
}
