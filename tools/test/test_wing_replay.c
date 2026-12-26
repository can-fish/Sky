#include "sky_test.h"
#include "code/app/sky_wing_replay.h"
#include "code/bsp/sky_uart.h"
#include <stdlib.h>
#include <string.h>

void test_wing(void);
static char trace[24000];
static unsigned used;
static int busy;

uint8_t sky_uart_init(void)
{
    used = 0u;
    trace[0] = '\0';
    return 1u;
}

uint16_t sky_uart_try_write(const char *line, uint16_t n)
{
    if (busy) { return 0u; }
    if (n > 12u) { n = 12u; }
    if (used + n >= sizeof(trace)) { CHECK(0, "UART capacity"); return 0u; }
    memcpy(trace + used, line, n);
    used += n;
    trace[used] = '\0';
    return n;
}

static void sample(FILE *f, const sky_wing_replay_t *r)
{
    const sky_course_t *c = &r->race.terrain.sim.course;
    const sky_wing_t *w = &r->wing;
    fprintf(f, "%lu,%u,%u,%u,%d,%d,%d,%d,%d,%u,%u,%u\n",
            (unsigned long)r->ticks * 5u, c->leg, (unsigned)c->phase, (unsigned)w->intent,
            (int)w->goal_mdeg, (int)w->cmd_mdeg, (int)w->actual_mdeg, (int)w->servo_cmd_mdeg,
            (int)r->shaft_mdeg, w->ready, r->race.dispatch.out.drive, (unsigned)w->fault);
}

static void run(const uint8_t order[4], const sky_wing_config_t *config, FILE *f, int first)
{
    const sky_wing_intent_t sequence[] = {
        SKY_WING_GROUND, SKY_WING_RUNUP, SKY_WING_LAUNCH, SKY_WING_GLIDE, SKY_WING_GROUND,
        SKY_WING_RUNUP, SKY_WING_LAUNCH, SKY_WING_GLIDE, SKY_WING_GROUND, SKY_WING_NEUTRAL
    };
    sky_wing_replay_t r;
    sky_track_replay_t *s = &r.race.terrain.sim;
    sky_course_t *c = &s->course;
    const sky_wing_t *w = &r.wing;
    const sky_dispatch_output_t *out = &r.race.dispatch.out;
    uint32_t now = UINT32_MAX - 38000000u;
    sky_wing_replay_init(&r, order, config, now);
    unsigned changes = 0u, confirmations = 0u, started = 0u;
    int max_step = config->rate_mdeg_s / 200;
    for (unsigned j = 0u; j < 31000u && !s->done; ++j) {
        sky_course_phase_t before = c->phase;
        sky_wing_intent_t prior = w->intent;
        int32_t cmd = w->servo_cmd_mdeg, shaft = r.shaft_mdeg, step = w->step_mdeg;
        now += 5000u;
        sky_wing_replay_poll(&r, now);
        if (s->failed) {
            printf("FAIL %u%u%u%u tick=%lu prior=%d x=%.2f race=%d wing=%d cmd=%d actual=%d\n",
                   order[0], order[1], order[2], order[3], (unsigned long)r.ticks, before,
                   s->x_mm, r.race.fault, w->fault, (int)w->cmd_mdeg, (int)w->actual_mdeg);
            CHECK(0, "unexpected failure");
            return;
        }
        if (f) { sample(f, &r); }
        CHECK(w->enabled && !w->fault, "valid command");
        CHECK(!j || (abs(w->servo_cmd_mdeg - cmd) <= max_step && abs(r.shaft_mdeg - shaft) <= max_step &&
              abs(w->step_mdeg - step) <= (max_step + 9) / 10), "shaft slew and acceleration");
        if (!j || prior != w->intent) {
            CHECK(changes < sizeof(sequence)/sizeof(sequence[0]) && sequence[changes] == w->intent,
                  "gear sequence");
            CHECK(changes == confirmations && !w->ready, "settled before switching, clear old confirmation");
            started = r.ticks;
            ++changes;
        }
        if (w->ready) {
            CHECK(abs(w->goal_mdeg - w->actual_mdeg) <= config->tolerance_mdeg && !w->step_mdeg,
                  "confirmed command and feedback");
            if (confirmations != changes) {
                unsigned delay = (r.ticks - started) * 5u;
                CHECK(delay >= config->settle_ms && delay <= config->timeout_ms, "confirmation time");
                if (first) { printf("gear=%u settled=%u ms\n", (unsigned)w->intent, delay); }
                ++confirmations;
            }
        }
        if (before == SKY_C_APPROACH && c->phase == SKY_C_RUNUP) {
            CHECK(w->ready && w->intent == SKY_WING_RUNUP, "drag reduction before runup");
        }
        if (before == SKY_C_RUNUP && c->phase == SKY_C_GLIDE) {
            CHECK(w->ready && w->intent == SKY_WING_LAUNCH && r.race.input.launch_window,
                  "launch angle confirmed within window");
        }
        if (c->phase == SKY_C_GLIDE || c->phase == SKY_C_OVER || c->phase == SKY_C_TOUCHDOWN) {
            CHECK(!out->drive && out->wing == SKY_WING_GLIDE, "no traction or early ground request");
        }
        if (out->drive && out->wing == SKY_WING_GROUND) {
            CHECK(w->intent == SKY_WING_GROUND && w->ready, "ground angle before traction");
        }
        if (c->phase == SKY_C_FINISHED) { CHECK(!out->drive && !out->track, "no drive during centering"); }
    }
    CHECK(s->done && !s->failed && c->phase == SKY_C_FINISHED && c->completed_mask == 15u &&
          c->flight_mask == 3u && !c->bypass_mask && r.race.terrain.check.passed == 4u,
          "two glides and four projects");
    CHECK(confirmations == 10u && changes == 10u && w->intent == SKY_WING_NEUTRAL && w->ready,
          "confirmed all gears and final neutral");
    if (busy) { CHECK(!used && s->dropped, "UART does not block"); busy = 0; }
    for (unsigned j = 0; j < 1100u; ++j) { now += 1000u; sky_wing_replay_poll(&r, now); }
    CHECK(strstr(trace, "WING V0.21 REPLAY FINISH\r\n"), "terminal status");
}

static void failures(void)
{
    sky_wing_replay_t r;
    sky_track_replay_t *s = &r.race.terrain.sim;
    sky_wing_config_t config = sky_wing_demo;
    config.target_mdeg[SKY_WING_LAUNCH] = 20000;
    sky_wing_replay_init(&r, sky_pace_demo, &config, 0u);
    CHECK(s->done && s->failed && r.wing.fault == SKY_WING_BAD_CONFIG, "invalid calibration rejected");

    for (unsigned scenario = 0; scenario < 3; ++scenario) {
        uint32_t t = 0u;
        sky_wing_replay_init(&r, sky_pace_demo, &sky_wing_demo, t);
        for (unsigned j = 0; j < 12000u && !s->done; ++j) {
            if (scenario == 0 && r.race.requested == SKY_WING_RUNUP) { r.stalled = 1u; }
            if (scenario == 1 && r.race.requested == SKY_WING_LAUNCH) { r.stalled = 1u; }
            if (scenario == 2 && s->course.phase == SKY_C_GLIDE) { r.dropout = 1u; }
            t += 5000u;
            sky_wing_replay_poll(&r, t);
        }
        CHECK(s->done && s->failed && s->course.phase == SKY_C_STOPPED && !r.race.dispatch.out.drive &&
              !s->track.valid && !r.wing.enabled && !r.wing.ready && !s->course.flight_mask, "fail closed");
        if (!scenario) { CHECK(r.wing.fault == SKY_WING_TIMEOUT, "stalled runup"); }
        if (scenario == 1) {
            printf("stalled launch: fault=%d x=%.1f remaining=%d mm\n",
                   r.race.fault, s->x_mm, (int)s->route.fix.remaining_mm);
            CHECK(!r.race.dispatch.launch_mask && r.race.fault == SKY_RACE_DISPATCH &&
                  !r.race.input.launch_window && s->route.fix.remaining_mm > (int32_t)SKY_TRACK_END_MM,
                  "missed launch window refused before track end");
        }
        if (scenario == 2) {
            CHECK(r.wing.fault == SKY_WING_STALE && r.race.dispatch.launch_mask == 1u,
                  "glide feedback dropout");
        }
        unsigned ticks = r.ticks;
        r.stalled = r.dropout = 0u;
        for (unsigned j = 0; j < 1100u; ++j) { t += 1000u; sky_wing_replay_poll(&r, t); }
        CHECK(ticks == r.ticks && strstr(trace, "WING V0.21 REPLAY FAIL\r\n"), "no auto-restart");
    }
}

int main(int argc, char **argv)
{
    test_wing();
    failures();
    if (sky_test_failures) { return sky_test_result(); }
    FILE *f = argc > 1 ? fopen(argv[1], "w") : NULL;
    if (argc > 1 && !f) { return 1; }
    if (f) {
        fputs("ms,leg,phase,wing,goal_mdeg,cmd_mdeg,actual_mdeg,servo_cmd_mdeg,servo_mdeg,ready,drive,fault\n", f);
    }
    unsigned count = 0;
    for (uint8_t a = 1; a <= 4; ++a) {
        for (uint8_t b = 1; b <= 4; ++b) {
            for (uint8_t c = 1; c <= 4; ++c) {
                if (a == b || a == c || b == c) { continue; }
                uint8_t order[] = {a, b, c, (uint8_t)(10-a-b-c)};
                busy = count == 1u;
                run(order, &sky_wing_demo, count ? NULL : f, count == 0u);
                if (sky_test_failures) { return sky_test_result(); }
                ++count;
            }
        }
    }
    if (f && fclose(f)) { return 1; }
    sky_wing_config_t reverse = sky_wing_demo;
    for (unsigned j = 0u; j < 3u; ++j) { reverse.servo_mdeg[j] = 2000 - reverse.servo_mdeg[j]; }
    run(sky_pace_demo, &reverse, NULL, 0);
    CHECK(count == 24u, "all orders");
    printf("V0.21 wing: %u orders + reverse linkage\n", count);
    return sky_test_result();
}
