#include "sky_test.h"
#include "code/app/sky_ground_replay.h"
#include "code/bsp/sky_uart.h"
#include <string.h>

static char trace[4096];
static unsigned used;
static uint8_t busy, online = 1u;

uint8_t sky_uart_init(void)
{
    used = 0u;
    trace[0] = '\0';
    return online;
}

uint16_t sky_uart_try_write(const char *data, uint16_t n)
{
    CHECK(online, "offline UART must not be accessed");
    if (busy) { return 0u; }
    if (n > 5u) { n = 5u; }
    CHECK(used + n < sizeof(trace), "trace overflow");
    if (used + n >= sizeof(trace)) { return 0u; }
    memcpy(trace + used, data, n);
    used += n;
    trace[used] = '\0';
    return n;
}

static void replay(void)
{
    sky_ground_replay_t r;
    uint32_t t = UINT32_MAX - 3500000u;
    sky_ground_replay_init(&r, t);
    sky_ground_replay_poll(&r, t + 4999u);
    CHECK(!r.index, "wait for first IMU frame");
    t += 25000u;
    sky_ground_replay_poll(&r, t);
    sky_ground_replay_poll(&r, t);
    CHECK(r.index == 1u, "late poll never fabricates intervening frames");
    uint32_t prior = 0u;
    for (unsigned i = 2u; i <= 2000u && !r.done; ++i) {
        t += 5000u;
        sky_ground_replay_poll(&r, t);
        if (i < 400u) {
            CHECK(!r.route.fix.valid && !r.ground.fused.valid_mask, "no position until alignment");
            continue;
        }
        CHECK(r.route.fix.valid && r.route.fix.has_entry && r.route.fix.entry_index == 4u,
              "continuous position delivered to route");
        CHECK(r.route.fix.along_mm + 100u >= prior && r.route.fix.along_mm <= prior + 100u,
              "no teleport along the route");
        prior = r.route.fix.along_mm;
        if (i == 500u) {
            CHECK(r.ground.status == SKY_GROUND_PREDICT && r.ground.fused.y_mm == 1010 &&
                  r.ground.fused.x_mm == 0, "wheel propagation between 1 Hz fixes");
        }
        if (i == 900u) {
            CHECK(r.attitude.yaw_cdeg >= 4499 && r.attitude.yaw_cdeg <= 4501 &&
                  r.ground.fused.x_mm > 350 && r.ground.fused.x_mm < 400 &&
                  r.ground.fused.y_mm > 4890 && r.ground.fused.y_mm < 4970,
                  "mid-turn IMU and wheel integration");
        }
        if (i == 1400u) {
            CHECK(r.ground.rejected == 1u && r.ground.status == SKY_GROUND_PREDICT &&
                  r.ground.fused.x_mm > 5200 && r.ground.fused.x_mm < 5400,
                  "GPS outlier skipped without moving route to another segment");
        }
    }
    CHECK(r.done && !r.failed && r.index == 2000u && r.ground.corrections == 8u &&
          r.ground.rejected == 1u && r.predictions == 1593u, "complete estimator replay");
    CHECK(r.course.count == 0u && r.course.phase == SKY_C_CRUISE &&
          r.route.fix.remaining_mm > 850 && r.route.fix.remaining_mm < 1100,
          "distance alone cannot trigger course entry");
    for (unsigned k = 0u; k < 20u; ++k) { sky_ground_replay_poll(&r, ++t); }
    if (busy) {
        CHECK(!used && r.dropped, "busy UART cannot block replay");
        busy = 0u;
        for (unsigned k = 0u; k < 1100u; ++k) {
            t += 1000u;
            sky_ground_replay_poll(&r, t);
        }
        CHECK(strstr(trace, "GROUND V0.16 REPLAY FINISH\r\n"), "repeat terminal report");
    } else if (online) {
        CHECK(!r.dropped && strstr(trace, "GROUND ms=2500 x=0 y=1010") &&
              strstr(trace, "rejected=1") && strstr(trace, "GROUND V0.16 REPLAY FINISH\r\n"),
              "partial writes yield intact telemetry");
        printf("%s", trace);
        printf("Final s=%lu mm, remaining=%ld mm, lateral=%ld mm\n", (unsigned long)prior,
               (long)r.route.fix.remaining_mm, (long)r.route.fix.lateral_mm);
    }
}

static void test_loss_and_recovery(void)
{
    sky_ground_replay_t r;
    sky_ground_replay_init(&r, 0u);
    for (uint32_t t = 5000u; t <= 2500000u; t += 5000u) { sky_ground_replay_poll(&r, t); }
    CHECK(r.route.fix.valid && r.route.along_mm == 1010u, "route initialized");
    sky_ground_input_t in = { .gps = &r.gps, .heading = &r.heading, .wheel = &r.wheel, .grounded = 1u };
    for (unsigned i = 1u; i <= 3u; ++i) {
        uint32_t t = 2500000u + 5000u * i;
        ++r.heading.seq;
        r.heading.t_sample_us = t;
        ++r.wheel.seq;
        r.wheel.t_us = t;
        r.wheel.slip = i == 1u;
        if (i == 3u) {
            ++r.gps.seq;
            r.gps.t_sample_us = t;
            r.gps.fix.lat_e7 = 95;
        }
        sky_ground_update(&r.ground, &in, t);
        sky_route_result_t result = sky_route_update(&r.route, &r.course, &r.ground.fused, t);
        if (i < 3u) {
            CHECK(result == SKY_R_NO_POS && !r.route.fix.valid && !r.route.fix.has_entry &&
                  r.route.along_mm == 1010u, "invalidate entry distance on slip and while awaiting GPS");
        } else {
            CHECK(result == SKY_R_OK && r.route.fix.valid && r.route.fix.along_mm == 1056u &&
                  r.route.fix.remaining_mm == 15892, "fresh GPS resumes local route estimation");
        }
    }
}

int main(void)
{
    replay();
    busy = 1u;
    replay();
    online = 0u;
    replay();
    test_loss_and_recovery();
    return sky_test_result();
}
