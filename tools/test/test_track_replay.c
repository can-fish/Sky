#include "sky_test.h"
#include "code/app/sky_track_replay.h"
#include "code/bsp/sky_uart.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static char trace[8192];
static unsigned used;
static int busy;
static FILE *csv;

uint8_t sky_uart_init(void)
{
    used = 0;
    trace[0] = '\0';
    return 1u;
}

uint16_t sky_uart_try_write(const char *data, uint16_t n)
{
    if (busy) { return 0u; }
    if (n > 5u) { n = 5u; }
    CHECK(used + n < sizeof(trace), "trace overflow");
    if (used + n >= sizeof(trace)) { return 0u; }
    memcpy(trace + used, data, n);
    used += n;
    trace[used] = '\0';
    return n;
}

/* 独立用车辆真值到整条有限折线的最短距离评分，不能用融合器自报的横向偏差代替。 */
static double distance_mm(const sky_track_replay_t *r)
{
    double best = 1e12;
    for (unsigned i = 1; i < r->route.count; ++i) {
        const sky_route_point_t *a = &r->route.points[i - 1], *b = a + 1;
        double x = r->x_mm - a->x_mm, y = r->y_mm - a->y_mm;
        double dx = b->x_mm - a->x_mm, dy = b->y_mm - a->y_mm;
        double k = (x * dx + y * dy) / (dx * dx + dy * dy);
        if (k < 0) { k = 0; }
        if (k > 1) { k = 1; }
        x -= dx * k;
        y -= dy * k;
        if (x * x + y * y < best) { best = x * x + y * y; }
    }
    return sqrt(best);
}

static void run(int offset)
{
    sky_track_replay_t r;
    uint32_t now = UINT32_MAX - 5700000u;
    sky_track_replay_init(&r, now);
    r.x_mm = (float)offset;
    if (csv) {
        fprintf(csv, "kind,ms,x_mm,y_mm,fx_mm,fy_mm,s_mm,lat_mm,look_mm,steer_mrad,v_mm_s,tx_mm,ty_mm\n");
        for (unsigned i = 0; i < r.route.count; ++i) {
            const sky_route_point_t *p = r.route.points + i;
            fprintf(csv, "path,,%ld,%ld,,,,,,,,,\n", (long)p->x_mm, (long)p->y_mm);
        }
    }
    sky_track_replay_poll(&r, now + 4999u);
    CHECK(!r.index, "5 ms sample period");
    now += 25000u;
    sky_track_replay_poll(&r, now);
    sky_track_replay_poll(&r, now);
    CHECK(r.index == 1u, "late poll consumes only one sample");
    int last = 0, turns = 0;
    double straight = 0, peak = 0, sum2 = 0;
    unsigned n = 0;
    uint32_t prev_s = 0;
    for (unsigned i = 2; !r.done && i < 5100u; ++i) {
        now += 5000u;
        sky_track_replay_poll(&r, now);
        if (i < 400u) {
            CHECK(!r.track.valid && !r.track.steer_mrad, "no steering before heading alignment");
            continue;
        }
        if (r.done || i % 2u) { continue; }
        const sky_track_t *c = &r.track;
        const sky_fused_state_t *f = &r.ground.fused;
        uint32_t s = r.route.fix.along_mm;
        CHECK(c->valid && c->seq == f->seq && c->t_us == f->t_us, "control uses current fused state");
        CHECK(abs(c->steer_mrad - last) <= SKY_TRACK_STEP_MRAD &&
              abs(c->steer_mrad) <= SKY_TRACK_LIMIT_MRAD, "bounded steering");
        CHECK(s + 100u >= prev_s && s <= prev_s + 200u, "continuous route progress");
        prev_s = s;
        last = c->steer_mrad;
        if (i == 400u) { CHECK(offset * last < 0, "correct initial offset toward line"); }
        if (s > 5000u && turns == 0 && last > 50) { ++turns; }
        if (s > 10000u && turns == 1 && last < -50) { ++turns; }
        if (s > 13000u && turns == 2 && last > 50) { ++turns; }
        if (s > 16000u && turns == 3 && last < -50) { ++turns; }
        double err = distance_mm(&r);
        if (s >= 3000u) {
            if (s < 4800u && err > straight) { straight = err; }
            if (err > peak) { peak = err; }
            sum2 += err * err;
            ++n;
        }
        if (csv) {
            fprintf(csv, "car,%u,%.3f,%.3f,%ld,%ld,%lu,%ld,%lu,%d,%ld,%ld,%ld\n",
                    i * 5u, r.x_mm, r.y_mm, (long)f->x_mm, (long)f->y_mm, (unsigned long)s,
                    (long)r.route.fix.lateral_mm, (unsigned long)c->look_mm, last, (long)f->v_mm_s,
                    (long)c->target_x_mm, (long)c->target_y_mm);
        }
    }
    printf("offset=%d mm, t=%lu ms, s=%lu mm, straight peak=%.1f mm, after 3 m peak=%.1f mm RMS=%.1f mm, turns=%d, end=(%.1f,%.1f)\n",
           offset, (unsigned long)r.index * 5, (unsigned long)r.route.along_mm,
           straight, peak, n ? sqrt(sum2 / n) : 0, turns, r.x_mm, r.y_mm);
    CHECK(n > 600 && straight < 80 && peak < 250 && turns == 4, "converge then alternate steering through bends");
    CHECKV(r.done && !r.failed && r.track.status == SKY_TRACK_END && !r.track.valid &&
          !r.track.steer_mrad && r.route.along_mm > 22000u, "finish at route endpoint", r.track.status);
    CHECK(!r.course.count && r.course.phase == SKY_C_CRUISE, "no fabricated obstacle evidence");
    if (busy) {
        CHECK(r.dropped && !used, "full UART cannot block tracking");
        busy = 0;
        /* 先允许尚未写出的第一行排空，再检查每秒重发的终态。 */
        for (unsigned k = 0; k < 1100u; ++k) {
            now += 1000u;
            sky_track_replay_poll(&r, now);
        }
    }
    for (unsigned k = 0; k < 32u; ++k) { sky_track_replay_poll(&r, ++now); }
    CHECK(strstr(trace, "TRACK V0.17 REPLAY FINISH\r\n"), "terminal UART report");
    if (!r.dropped) { printf("%s", trace); }
}

int main(int argc, char **argv)
{
    if (argc == 2) {
        csv = fopen(argv[1], "w");
        if (!csv) { perror(argv[1]); return 1; }
    }
    run(400);
    if (csv) {
        CHECK(!ferror(csv), "write trace");
        CHECK(fclose(csv) == 0, "close trace");
        csv = NULL;
    }
    busy = 1;
    run(-400);
    return sky_test_result();
}
