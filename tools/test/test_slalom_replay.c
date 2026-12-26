#include "sky_test.h"
#include "code/app/sky_slalom_replay.h"
#include "code/bsp/sky_uart.h"
#include <math.h>
#include <string.h>

static char trace[8192];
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
    CHECK(used + n < sizeof(trace), "trace capacity");
    if (used + n >= sizeof(trace)) { return 0; }
    memcpy(trace + used, text, n);
    used += n;
    trace[used] = '\0';
    return n;
}

static void header(FILE *f, const sky_slalom_replay_t *r)
{
    const sky_envelope_t *e = &r->map.shape;
    fprintf(f, "{\"geometry\":{\"front\":%d,\"rear\":%d,\"halfWidth\":%d,\"wingFront\":%d,"
               "\"wingRear\":%d,\"halfSpan\":%d,\"radius\":%d,\"margin\":%d},\"cones\":[",
            (int)e->front, (int)e->rear, (int)e->half_width, (int)e->wing_front, (int)e->wing_rear,
            (int)e->half_span, (int)e->radius, (int)e->margin);
    for (unsigned i = 0; i < r->map.count; ++i) {
        fprintf(f, "%s[%ld,%ld]", i ? "," : "", (long)r->map.cones[i].x, (long)r->map.cones[i].y);
    }
    fprintf(f, "],\"path\":[");
    for (unsigned i = 0; i < r->plan.count; ++i) {
        const sky_route_point_t *p = &r->plan.points[i];
        fprintf(f, "%s[%ld,%ld]", i ? "," : "", (long)p->x_mm, (long)p->y_mm);
    }
    fprintf(f, "],\"samples\":[");
}

static void sample(FILE *f, const sky_slalom_replay_t *r)
{
    const sky_track_replay_t *s = &r->sim;
    const sky_clearance_t *v = &r->check.current;
    fprintf(f, "%s[%lu,%.3f,%.3f,%.7f,%ld,%ld,%.3f,%.3f,%.3f,%.3f,%u,%ld]",
            s->index == 400u ? "" : ",\n", (unsigned long)s->index * 5, s->x_mm, s->y_mm, s->yaw_rad,
            (long)s->track.target_x_mm, (long)s->track.target_y_mm, v->body, v->wing, v->left_tip,
            v->right_tip, (unsigned)r->check.passed, (long)s->track.steer_mrad);
}

static void run(const char *name, const sky_slalom_map_t *m, FILE *file)
{
    sky_slalom_replay_t r;
    sky_track_replay_t *s = &r.sim;
    uint32_t t = UINT32_MAX - 5000000u;
    sky_slalom_replay_init(&r, m, t);
    CHECK(!s->failed && r.planning == SKY_SLALOM_OK, "valid route and shared tracking model");
    if (file) { header(file, &r); }
    unsigned passed = 0u;
    int direction = r.plan.first_side;
    printf("%s: ", name);
    for (unsigned i = 0; !s->done && i < 8050u; ++i) {
        t += 5000u;
        sky_slalom_replay_poll(&r, t);
        if (file && s->track.valid) { sample(file, &r); }
        if (!s->done && s->index >= 400u) {
            CHECK(s->track.valid && s->route.fix.valid && !s->route.fix.has_entry, "local route active");
            CHECK(!s->course.count, "do not count completion at last gap");
        }
        if (r.check.passed != passed) {
            ++passed;
            direction = -direction;
            CHECK(r.check.passed == passed && s->course.passed == passed &&
                  s->course.last_side == direction, "one alternating GAP per geometric crossing");
            printf("%s@%lu ", direction < 0 ? "L" : "R", (unsigned long)s->index * 5);
        }
    }
    if (file) { fprintf(file, "]}\n"); }
    const sky_clearance_t *v = &r.check.minimum;
    printf("t=%.3f body=%.1f wing=%.1f left=%.1f right=%.1f check=%d track=%d end=(%.1f,%.1f)\n",
           s->index * 0.005, v->body, v->wing, v->left_tip, v->right_tip,
           r.check.result, s->track.status, s->x_mm, s->y_mm);
    CHECK(s->done && !s->failed && s->track.status == SKY_TRACK_END &&
          r.check.result == SKY_SLALOM_OK && passed == m->count - 1u, "complete every gap");
    CHECK(v->body > m->shape.margin && v->wing > m->shape.margin &&
          v->left_tip > m->shape.margin && v->right_tip > m->shape.margin, "clearance passes");
    CHECK(s->course.phase == SKY_C_CRUISE && s->course.completed_mask == (1u << (SKY_ELEMENT_CONES - 1u)) &&
          s->course.count == 1u && !s->track.valid, "one confirmed exit only");
    if (busy) { CHECK(!used && s->dropped, "UART cannot stall model"); busy = 0; }
    for (unsigned i = 0; i < 1100u; ++i) { t += 1000u; sky_slalom_replay_poll(&r, t); }
    CHECK(strstr(trace, "SLALOM V0.18 REPLAY FINISH\r\n"), "terminal status");
}

int main(int argc, char **argv)
{
    FILE *f = NULL;
    if (argc == 2) {
        f = fopen(argv[1], "w");
        if (!f) { perror(argv[1]); return 1; }
    }
    sky_slalom_map_t map = sky_slalom_demo;
    run("five cones", &map, f);
    if (f) {
        CHECK(!ferror(f), "write trace");
        CHECK(fclose(f) == 0, "close trace");
    }
    for (unsigned i = 0; i < map.count; ++i) { map.cones[i].y *= -1; }
    busy = 1;
    run("mirrored", &map, NULL);
    map = sky_slalom_demo;
    map.cones[2].x += 200;
    map.cones[3].x -= 150;
    run("uneven", &map, NULL);
    map = sky_slalom_demo;
    map.count = 3u;
    map.exit.x = 20400;
    run("three cones", &map, NULL);
    map = sky_slalom_demo;
    map.count = 6u;
    map.cones[5] = (sky_xy_t){27000, 200};
    map.exit.x = 33000;
    run("six cones", &map, NULL);
    for (unsigned i = 0; i < map.count; ++i) {
        map.cones[i] = (sky_xy_t){-map.cones[i].y, map.cones[i].x};
    }
    map.exit = (sky_xy_t){0, 33000};
    run("rotated north", &map, NULL);
    map = sky_slalom_demo;
    map.cones[1].x = map.cones[0].x + 500;
    sky_slalom_replay_t r;
    sky_slalom_replay_init(&r, &map, 0u);
    CHECK(r.sim.failed && r.sim.course.phase == SKY_C_STOPPED && !r.sim.track.valid, "reject narrow layout");
    sky_slalom_replay_init(&r, &sky_slalom_demo, 0u);
    for (uint32_t t = 5000u; t <= 8505000u; t += 5000u) { sky_slalom_replay_poll(&r, t); }
    CHECK(r.check.passed == 1u && !r.sim.failed, "one real crossing before loss");
    r.sim.wheel.slip = 1u;
    sky_slalom_replay_poll(&r, 8510000u);
    CHECK(r.sim.failed && r.sim.course.phase == SKY_C_STOPPED && !r.sim.track.valid &&
          !r.sim.course.count && r.check.passed == 1u, "tracking loss stops without completing cones");
    return sky_test_result();
}
