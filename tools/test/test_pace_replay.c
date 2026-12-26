#include "sky_test.h"
#include "code/app/sky_pace_replay.h"
#include "code/bsp/sky_uart.h"
#include <stdlib.h>
#include <string.h>

void test_pace_policy(void);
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
    if (n > 8u) { n = 8u; }
    if (used + n >= sizeof(trace)) { CHECK(0, "UART trace overflow"); return 0u; }
    memcpy(trace + used, text, n);
    used += n;
    trace[used] = '\0';
    return n;
}

static void sample(FILE *f, const sky_pace_replay_t *r)
{
    const sky_track_replay_t *s = &r->sim;
    const sky_pace_t *p = &r->pace;
    fprintf(f, "%lu,%u,%lu,", (unsigned long)r->ticks * 5u, s->course.leg,
            (unsigned long)s->route.fix.along_mm);
    if (s->course.phase == SKY_C_CRUISE && s->course.count < 2u * (s->course.leg + 1u)) {
        fprintf(f, "%ld", (long)s->route.fix.remaining_mm);
    }
    fprintf(f, ",%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%u,%u\n",
            r->vision.element, p->element, (unsigned)p->phase, (long)p->lead_mm,
            (long)p->goal_mm_s, (long)p->ref.v_mm_s, (long)s->ground.fused.v_mm_s,
            (long)s->speed_mm_s, p->late, r->check.passed);
}

static void run(const uint8_t order[4], FILE *file, int first)
{
    static const int target[] = {2000, 2600, 1300, 2200, 1600};
    sky_pace_replay_t r;
    sky_track_replay_t *s = &r.sim;
    const sky_pace_t *p = &r.pace;
    uint32_t now = UINT32_MAX - 7000000u;
    sky_pace_replay_init(&r, order, now);
    unsigned entered = 0u, approaches = 0u, exits = 0u, recovered = 0u;
    int previous = 2000, start_mm = 0;
    sky_pace_phase_t old = SKY_PACE_CRUISE;
    for (unsigned i = 0; i < 20010u && !s->done; ++i) {
        now += 5000u;
        sky_pace_replay_poll(&r, now);
        if (s->done || s->index < 400u || s->index % 4u) { continue; }
        if (file) { sample(file, &r); }
        CHECK(abs(p->ref.v_mm_s - previous) <= 15, "20 ms slew");
        CHECK(!p->late && p->phase != SKY_PACE_STOP && p->phase != SKY_PACE_CAUTION, "normal conditions");
        CHECK(s->track.valid && s->route.fix.valid && !p->ref.wing, "tracking without wing actuation");
        if (p->phase == SKY_PACE_APPROACH && old != p->phase) {
            start_mm = s->route.fix.remaining_mm;
            CHECK(start_mm > 0 && start_mm <= p->lead_mm && p->lead_mm - start_mm < 100,
                  "trigger before entry, within one decision and projection tolerance");
            CHECK(approaches < 4u && p->element == order[approaches], "recognized in scene order");
            ++approaches;
        }
        if (p->phase == SKY_PACE_HOLD) {
            int goal = target[s->course.element];
            CHECK(p->element == s->course.element && !r.vision.valid, "hold without visual frames");
            CHECK(p->ref.v_mm_s == goal && s->speed_mm_s == goal, "steady from entry to exit");
            CHECK(abs(s->ground.fused.v_mm_s - goal) < 30, "fused speed near goal");
            if (old != p->phase) {
                CHECK(old == SKY_PACE_APPROACH && p->ref.mode == SKY_MOTION_ELEMENT, "approach before hold");
                if (first) { printf("element=%u start=%d mm entry=%d mm/s\n",
                                    p->element, start_mm, (int)s->speed_mm_s); }
                ++entered;
            }
        }
        if (old == SKY_PACE_HOLD && p->phase != old) {
            CHECK(p->phase == SKY_PACE_RECOVER && s->course.count == entered, "confirmed exit");
            ++exits;
        }
        if (old == SKY_PACE_RECOVER && p->phase == SKY_PACE_CRUISE) {
            CHECK(s->speed_mm_s == 2000 && !p->element, "cruise restored");
            ++recovered;
        }
        previous = p->ref.v_mm_s;
        old = p->phase;
    }
    if (s->failed) {
        printf("failed at tick=%lu leg=%u x=%.1f route=%d track=%d course=%d cones=%d\n",
               (unsigned long)r.ticks, s->course.leg, s->x_mm, s->route.fix.result,
               s->track.status, s->course.phase, r.check.result);
    }
    CHECK(s->done && !s->failed && s->course.phase == SKY_C_FINISHED, "finished");
    CHECK(approaches == 4 && entered == 4 && exits == 4 && recovered == 4, "all phases, all projects");
    CHECK(s->course.completed_mask == 15u && s->course.bypass_mask == 3u && !s->course.flight_mask,
          "2+2, bypass both transitions");
    CHECK(r.check.passed == 4u && r.check.minimum.wing > 100 && r.check.minimum.body > 100,
          "V0.18 gaps and clearance");
    CHECK(!p->ref.v_mm_s && !s->track.valid, "terminal references cleared");
    if (busy) { CHECK(!used && s->dropped > 0, "UART backpressure"); busy = 0; }
    for (unsigned i = 0; i < 1100u; ++i) { now += 1000u; sky_pace_replay_poll(&r, now); }
    CHECK(strstr(trace, "PACE V0.19 REPLAY FINISH\r\n"), "UART terminal status");
}

/* 在一次独立回放中给四项分别注入短暂的降速或超速，观察 5 ms 车模闭环。 */
static void disturb(void)
{
    sky_pace_replay_t r;
    sky_track_replay_t *s = &r.sim;
    uint32_t t = 0u;
    unsigned injected = 0u, settled = 0u, elapsed = 0u;
    int32_t target = 0;
    sky_pace_replay_init(&r, sky_pace_demo, t);
    while (!s->done && t < 100000000u) {
        t += 5000u;
        sky_pace_replay_poll(&r, t);
        /* 5 ms 出区事件可能先于下一次 20 ms 决策。两者都在区内时才施加扰动。 */
        if (r.pace.phase != SKY_PACE_HOLD || s->course.phase != SKY_C_ELEMENT) { continue; }
        if (injected == s->course.count) {
            target = r.pace.goal_mm_s;
            s->speed_mm_s += (injected % 2u) ? 150 : -150;
            ++injected;
            elapsed = 0u;
        } else if (settled < injected) {
            CHECK(r.pace.ref.v_mm_s == target, "disturbance does not change the zone setpoint");
            if (++elapsed == 30u) {
                CHECK(s->speed_mm_s == target, "model recovers 150 mm/s within 150 ms");
                ++settled;
            }
        }
    }
    CHECK(settled == 4u && s->done && !s->failed, "disturbance run completed");
}

int main(int argc, char **argv)
{
    test_pace_policy();
    disturb();
    sky_pace_replay_t r;
    const uint8_t repeated[] = {1, 1, 3, 4};
    sky_pace_replay_init(&r, repeated, 0u);
    CHECK(r.sim.done && r.sim.failed && r.sim.course.phase == SKY_C_STOPPED, "reject repeated project");
    sky_pace_replay_init(&r, sky_pace_demo, 0u);
    sky_pace_replay_poll(&r, 50000u);
    CHECK(r.ticks == 1u, "no catch-up burst");
    FILE *file = argc > 1 ? fopen(argv[1], "w") : NULL;
    if (argc > 1 && !file) { return 1; }
    if (file) { fputs("ms,leg,along_mm,remaining_mm,obs,element,phase,lead_mm,goal,ref,fused,actual,late,gaps\n", file); }
    unsigned count = 0;
    for (uint8_t a = 1; a <= 4; ++a) {
        for (uint8_t b = 1; b <= 4; ++b) {
            for (uint8_t c = 1; c <= 4; ++c) {
                if (a == b || b == c || c == a) { continue; }
                uint8_t order[] = {a, b, c, (uint8_t)(10 - a - b - c)};
                busy = count == 1u;
                run(order, count ? NULL : file, count == 0u);
                ++count;
                if (sky_test_failures) { return sky_test_result(); }
            }
        }
    }
    if (file && fclose(file)) { return 1; }
    CHECK(count == 24u, "permutation coverage");
    printf("V0.19 pace: %u orders, %u elements\n", count, count * 4);
    return sky_test_result();
}
