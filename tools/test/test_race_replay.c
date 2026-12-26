#include "sky_test.h"
#include "code/app/sky_race_replay.h"
#include "code/bsp/sky_uart.h"
#include <string.h>
#include <math.h>

void test_dispatch(void);
static char trace[24000];
static unsigned used;
static int busy;

uint8_t sky_uart_init(void)
{
    used = 0u;
    trace[0] = '\0';
    return 1u;
}

uint16_t sky_uart_try_write(const char *text, uint16_t n)
{
    if (busy) { return 0u; }
    if (n > 12u) { n = 12u; }
    if (used + n >= sizeof(trace)) { CHECK(0, "UART overflow"); return 0u; }
    memcpy(trace + used, text, n);
    used += n;
    trace[used] = '\0';
    return n;
}

static void sample(FILE *file, const sky_race_replay_t *r)
{
    const sky_track_replay_t *s = &r->terrain.sim;
    const sky_dispatch_output_t *o = &r->dispatch.out;
    fprintf(file, "%lu,%.2f,%.2f,%d,%d,%u,%u,%u,%u,%u,%u,%u,%d,%d,%u\n",
        (unsigned long)s->index * 5, s->x_mm, s->y_mm, (int)s->speed_mm_s, (int)o->target_mm_s,
        (unsigned)s->course.phase, s->course.leg, s->course.element, s->course.count,
        r->terrain.check.passed, (unsigned)o->wing, o->drive, (int)r->height_mm,
        (int)s->track.steer_mrad, (unsigned)r->terrain.pace.phase);
}

static void run(const uint8_t order[4], FILE *file, int first)
{
    const sky_course_phase_t expected[] = {
        SKY_C_ELEMENT, SKY_C_CRUISE, SKY_C_ELEMENT, SKY_C_CRUISE,
        SKY_C_APPROACH, SKY_C_RUNUP, SKY_C_GLIDE, SKY_C_OVER, SKY_C_TOUCHDOWN,
        SKY_C_RECOVER, SKY_C_TURN, SKY_C_ALIGN,
        SKY_C_APPROACH, SKY_C_RUNUP, SKY_C_GLIDE, SKY_C_OVER, SKY_C_TOUCHDOWN,
        SKY_C_CRUISE, SKY_C_ELEMENT, SKY_C_CRUISE, SKY_C_ELEMENT, SKY_C_CRUISE, SKY_C_FINISHED
    };
    sky_race_replay_t r;
    sky_track_replay_t *s = &r.terrain.sim;
    sky_course_t *c = &s->course;
    const sky_dispatch_output_t *o = &r.dispatch.out;
    uint32_t now = UINT32_MAX - 36000000u;
    sky_race_replay_init(&r, order, now);
    unsigned n = 0, approaches = 0, holds = 0, recoveries = 0;
    int accel = 0, slow = 0;
    for (unsigned k = 0; k < 30010u && !s->done; ++k) {
        float x = s->x_mm, y = s->y_mm;
        sky_course_phase_t old = c->phase;
        sky_pace_phase_t pace = r.terrain.pace.phase;
        sky_wing_intent_t wing = o->wing;
        int speed = s->speed_mm_s;
        now += 5000u;
        sky_race_replay_poll(&r, now);
        if (s->failed) {
            printf("FAIL order %u%u%u%u i=%lu fault=%d phase=%d x=%.2f y=%.2f yaw=%.4f v=%d "
                   "route=%d track=%d ground=%d slalom=%d\n", order[0], order[1], order[2], order[3],
                   (unsigned long)s->index, r.fault, old, s->x_mm, s->y_mm, s->yaw_rad, (int)s->speed_mm_s,
                   s->route.fix.result, s->track.status, s->ground.status, r.terrain.check.result);
            CHECK(0, "unexpected stop");
            return;
        }
        CHECK(s->index == k + 1u && hypotf(s->x_mm - x, s->y_mm - y) <= 20.1f, "continuous world pose");
        if (s->index < 400u) { continue; }
        if (file && (k % 4u == 3u || old != c->phase || wing != o->wing || r.height_mm == 500)) {
            sample(file, &r);
        }
        if (old != c->phase) {
            CHECK(n < sizeof(expected)/sizeof(expected[0]) && expected[n] == c->phase, "ideal course sequence");
            ++n;
            if (c->phase == SKY_C_ELEMENT) {
                CHECK(c->count < 4u && c->element == order[c->count], "scene order");
            }
            if (c->phase == SKY_C_GLIDE) {
                CHECK(wing == SKY_WING_LAUNCH && s->speed_mm_s == 4000, "liftoff after launch request");
                CHECK(c->leg ? s->x_mm > 82000 : s->x_mm < 76000, "launch before near edge");
            }
            if (c->phase == SKY_C_OVER) {
                CHECK(c->leg ? s->x_mm < 75600 : s->x_mm > 82400, "full clearance");
            }
            if (old == SKY_C_TOUCHDOWN) {
                CHECK(s->ground.tracking && o->drive && r.input.stable, "reacquire before traction");
            }
        }
        if (pace != r.terrain.pace.phase) {
            approaches += r.terrain.pace.phase == SKY_PACE_APPROACH;
            holds += r.terrain.pace.phase == SKY_PACE_HOLD;
            recoveries += r.terrain.pace.phase == SKY_PACE_RECOVER;
        }
        if (c->phase == SKY_C_GLIDE || c->phase == SKY_C_OVER || c->phase == SKY_C_TOUCHDOWN) {
            CHECK(!o->drive && !o->track && !s->track.valid && !o->target_mm_s &&
                  o->wing == SKY_WING_GLIDE, "no traction or steering before stable landing");
            if (c->phase != SKY_C_TOUCHDOWN) { CHECK(!s->ground.tracking, "no wheel dead reckoning"); }
            if (old == SKY_C_GLIDE || old == SKY_C_OVER) { CHECK(s->speed_mm_s < speed, "passive glide"); }
        }
        if (c->phase == SKY_C_RECOVER && s->speed_mm_s == 2600) { accel = 1; }
        if (c->phase == SKY_C_TURN && s->speed_mm_s == 1500 && s->x_mm < 104000) { slow = accel; }
    }
    CHECK(n == sizeof(expected)/sizeof(expected[0]) && s->done && !s->failed, "all phases complete");
    CHECK(approaches == 4 && holds == 4 && recoveries == 4, "all pace cycles");
    CHECK(c->completed_mask == 15u && c->flight_mask == 3u && !c->bypass_mask &&
          r.dispatch.launch_mask == 3u && r.dispatch.clear_mask == 3u && r.dispatch.stable_mask == 3u,
          "independent evidence for both flights");
    CHECK(r.terrain.check.passed == 4u && r.terrain.check.minimum.wing > 100.0f, "slalom clearance");
    CHECK(slow && r.passed_far && r.turn_min_mm >= 1500.0f, "ground U-turn around marker");
    CHECK(r.runup_mm[0] >= 11000u && r.runup_mm[1] >= 11000u, "both runups measured");
    CHECK(!o->drive && !o->track && !o->target_mm_s && !o->wing && !s->track.valid, "finish outputs clear");
    if (busy) { CHECK(!used && s->dropped, "blocked UART"); busy = 0; }
    for (unsigned j = 0; j < 1100u; ++j) { now += 1000u; sky_race_replay_poll(&r, now); }
    CHECK(strstr(trace, "RACE V0.20 REPLAY FINISH\r\n"), "finish summary");
    if (first) {
        printf("t=%.3f runups=%lu/%lu mm turn_min=%.1f mm wing_min=%.1f mm\n",
               s->index * 0.005, (unsigned long)r.runup_mm[0], (unsigned long)r.runup_mm[1],
               r.turn_min_mm, r.terrain.check.minimum.wing);
    }
}

static void test_abort(void)
{
    sky_race_replay_t r;
    sky_track_replay_t *s = &r.terrain.sim;
    const uint8_t bad[] = {1, 3, 3, 4};
    sky_race_replay_init(&r, bad, 0u);
    CHECK(s->failed && s->done && !r.dispatch.out.drive, "bad order rejected");
    sky_race_replay_init(&r, sky_pace_demo, 0u);
    uint32_t now = 50000u;
    sky_race_replay_poll(&r, now);
    CHECK(s->index == 1u, "delayed poll does not replay old inputs");
    for (unsigned j = 1; j < 450u; ++j) {
        now += 5000u;
        sky_race_replay_poll(&r, now);
    }
    CHECK(s->track.valid && r.dispatch.out.drive, "ground control active before fault");
    s->ground.tracking = 0u; /* 失去定位，下一次卫星定位尚未到达 */
    for (unsigned j = 0; j < 230u; ++j) {
        now += 5000u;
        sky_race_replay_poll(&r, now);
    }
    CHECK(r.fault == SKY_RACE_ROUTE && s->index == 451u && s->failed && s->done &&
          s->course.phase == SKY_C_STOPPED && !r.dispatch.out.drive && !s->track.valid &&
          !r.terrain.pace.ref.v_mm_s && strstr(trace, "RACE V0.20 REPLAY FAIL\r\n"),
          "loss of ground position latches failure, clears outputs and reports");
}

int main(int argc, char **argv)
{
    test_dispatch();
    test_abort();
    FILE *f = argc > 1 ? fopen(argv[1], "w") : NULL;
    if (argc > 1 && !f) { return 1; }
    if (f) { fputs("ms,x_mm,y_mm,speed,ref,phase,leg,element,count,gaps,wing,drive,height_mm,steer,pace\n", f); }
    unsigned count = 0;
    for (uint8_t a = 1; a <= 4; ++a) {
        for (uint8_t b = 1; b <= 4; ++b) {
            for (uint8_t c = 1; c <= 4; ++c) {
                if (a == b || a == c || b == c) { continue; }
                uint8_t order[4] = {a,b,c,(uint8_t)(10-a-b-c)};
                busy = count == 1u;
                run(order, count ? NULL : f, count == 0u);
                if (sky_test_failures) { return sky_test_result(); }
                ++count;
            }
        }
    }
    if (f && fclose(f)) { return 1; }
    CHECK(count == 24u, "all orders");
    printf("V0.20 race: %u orders, %u glides\n", count, 2u * count);
    return sky_test_result();
}
