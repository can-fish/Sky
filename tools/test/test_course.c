#include "sky_test.h"
#include "code/app/sky_course_replay.h"
#include "code/bsp/sky_uart.h"
#include <string.h>

static char trace[4096];
static unsigned trace_used;
static uint8_t uart_ok, uart_full;

uint8_t sky_uart_init(void)
{
    trace_used = 0u;
    trace[0] = '\0';
    return uart_ok;
}

uint16_t sky_uart_try_write(const char *data, uint16_t length)
{
    CHECK(uart_ok, "no writes after UART init failure");
    if (uart_full) { return 0u; }
    if (length > 5u) { length = 5u; }
    CHECK(trace_used + length < sizeof(trace), "trace capacity");
    if (trace_used + length >= sizeof(trace)) { return 0u; }
    memcpy(trace + trace_used, data, length);
    trace_used += length;
    trace[trace_used] = '\0';
    return length;
}

static sky_course_t course;
static uint32_t now;
static uint32_t seq;

static void reset(void)
{
    sky_course_reset(&course);
    now = 0u;
    seq = 0u;
    CHECK(course.phase == SKY_C_OFF && course.leg == 0u && !course.seen &&
          !course.completed_mask && !course.flight_mask && !course.bypass_mask,
          "reset clears course progress");
}

static sky_course_event_t event(sky_course_kind_t kind)
{
    now += 1000u;
    return (sky_course_event_t){
        .seq = ++seq, .t_us = now, .kind = kind, .confirmed = 1u, .leg = course.leg
    };
}

static void expect(sky_course_event_t e, sky_course_result_t result, sky_course_phase_t phase)
{
    sky_course_t before = course;
    sky_course_result_t actual = sky_course_apply(&course, &e, now);
    if (actual != result || course.phase != phase)
    {
        printf("  seq=%lu kind=%d leg=%u got result=%d phase=%d, expected result=%d phase=%d\n",
               (unsigned long)e.seq, (int)e.kind, (unsigned)e.leg, (int)actual, (int)course.phase,
               (int)result, (int)phase);
    }
    CHECK(actual == result && course.phase == phase, "event result and phase");
    if (result != SKY_C_OK && result != SKY_C_EARLY_TOUCH)
    {
        CHECK(course.leg == before.leg && course.count == before.count &&
              course.completed_mask == before.completed_mask && course.element == before.element &&
              course.gaps == before.gaps && course.passed == before.passed &&
              course.last_side == before.last_side && course.flight_mask == before.flight_mask &&
              course.bypass_mask == before.bypass_mask, "rejected event leaves progress intact");
    }
}

static void advance(sky_course_kind_t kind, sky_course_phase_t phase)
{
    expect(event(kind), SKY_C_OK, phase);
}

static sky_course_event_t element_event(sky_course_kind_t kind, uint8_t element)
{
    sky_course_event_t e = event(kind);
    e.element = element;
    return e;
}

static sky_course_event_t gap(uint8_t n, int8_t side)
{
    sky_course_event_t e = element_event(SKY_E_GAP, SKY_ELEMENT_CONES);
    e.gap = n;
    e.side = side;
    return e;
}

static void pass_element(uint8_t element, int8_t first_side)
{
    sky_course_event_t enter = element_event(SKY_E_ENTER, element);
    if (element == SKY_ELEMENT_CONES)
        enter.gaps = 2u;
    expect(enter, SKY_C_OK, SKY_C_ELEMENT);
    if (element == SKY_ELEMENT_CONES)
    {
        expect(gap(1u, first_side), SKY_C_OK, SKY_C_ELEMENT);
        expect(gap(2u, -first_side), SKY_C_OK, SKY_C_ELEMENT);
    }
    expect(element_event(SKY_E_EXIT, element), SKY_C_OK, SKY_C_CRUISE);
}

static sky_course_event_t runup(uint32_t available_mm, uint32_t required_mm)
{
    sky_course_event_t e = event(SKY_E_RUNUP);
    e.available_mm = available_mm;
    e.required_mm = required_mm;
    return e;
}

static void cross(uint8_t bypass, sky_course_phase_t next)
{
    if (bypass)
    {
        advance(SKY_E_BYPASS, next);
        return;
    }
    expect(runup(1000u, 1000u), SKY_C_OK, SKY_C_RUNUP);
    advance(SKY_E_LIFTOFF, SKY_C_GLIDE);
    advance(SKY_E_CLEAR, SKY_C_OVER);
    advance(SKY_E_TOUCH, SKY_C_TOUCHDOWN);
    advance(SKY_E_STABLE, next);
}

/* 每种项目排列及跨区方式均按相同场地复核入口。返回时同一坐标对应不同航点。 */
static void check_entry(sky_route_t *r, int32_t x, uint8_t index)
{
    sky_fused_state_t p = { .seq = seq, .t_us = now, .valid_mask = SKY_VALID_POS, .x_mm = x };
    CHECK(sky_route_update(r, &course, &p, now) == SKY_R_OK, "route accepts current leg");
    if (index) {
        CHECK(r->fix.has_entry && r->fix.entry_index == index && r->fix.remaining_mm == 1000,
              "correct entry one metre ahead");
    } else {
        CHECK(!r->fix.has_entry, "no further entry for this leg");
    }
}

static void complete_course(const uint8_t order[4], uint8_t bypass)
{
    static const sky_route_point_t out[] = {
        {0, 0, SKY_R_VIA}, {1000, 0, SKY_R_ENTRY}, {2000, 0, SKY_R_ENTRY}, {3000, 0, SKY_R_FLIGHT}
    };
    static const sky_route_point_t back[] = {
        {4000, 0, SKY_R_VIA}, {3000, 0, SKY_R_FLIGHT}, {2000, 0, SKY_R_ENTRY}, {1000, 0, SKY_R_ENTRY}
    };
    sky_route_t route;
    int8_t first_side = (bypass & 1u) ? -1 : 1;

    reset();
    advance(SKY_E_START, SKY_C_CRUISE);
    CHECK(sky_route_init(&route, out, 4u, 0u), "outbound map");
    check_entry(&route, 0, 1u);
    pass_element(order[0], first_side);
    check_entry(&route, 1000, 2u);
    pass_element(order[1], first_side);
    advance(SKY_E_PREPARE, SKY_C_APPROACH);
    check_entry(&route, 2000, 3u);
    cross(bypass & 1u, SKY_C_RECOVER);
    check_entry(&route, 3000, 0u);
    advance(SKY_E_SLOW, SKY_C_TURN);
    advance(SKY_E_TURN, SKY_C_ALIGN);
    CHECK(course.leg == 1u, "turn establishes the return leg");
    advance(SKY_E_ALIGN, SKY_C_APPROACH);
    CHECK(sky_route_init(&route, back, 4u, 1u), "return map");
    check_entry(&route, 4000, 1u);
    cross(bypass & 2u, SKY_C_CRUISE);
    check_entry(&route, 3000, 2u);
    pass_element(order[2], first_side);
    check_entry(&route, 2000, 3u);
    pass_element(order[3], first_side);
    check_entry(&route, 1000, 0u);
    advance(SKY_E_FINISH, SKY_C_FINISHED);
    CHECK(course.leg == 1u && course.completed_mask == 15u &&
          course.bypass_mask == bypass && course.flight_mask == (3u ^ bypass),
          "finished with all elements and both crossings recorded");
}

static unsigned check_permutations(uint8_t order[4], unsigned depth, unsigned used)
{
    unsigned total = 0u;
    if (depth == 4u)
    {
        for (uint8_t bypass = 0u; bypass < 4u; ++bypass)
            complete_course(order, bypass);
        return 4u;
    }
    for (uint8_t element = SKY_ELEMENT_RAMP; element <= SKY_ELEMENT_CONES; ++element)
    {
        unsigned bit = 1u << (element - 1u);
        if (!(used & bit))
        {
            order[depth] = element;
            total += check_permutations(order, depth + 1u, used | bit);
        }
    }
    return total;
}

static void test_elements(void)
{
    sky_course_event_t e;

    reset();
    advance(SKY_E_START, SKY_C_CRUISE);
    expect(event(SKY_E_PREPARE), SKY_C_ORDER, SKY_C_CRUISE);
    expect(event(SKY_E_FINISH), SKY_C_ORDER, SKY_C_CRUISE);

    e = element_event(SKY_E_ENTER, SKY_ELEMENT_CONES);
    expect(e, SKY_C_GAP_ERROR, SKY_C_CRUISE);
    e = element_event(SKY_E_ENTER, SKY_ELEMENT_CONES);
    e.gaps = 2u;
    expect(e, SKY_C_OK, SKY_C_ELEMENT);
    expect(gap(2u, 1), SKY_C_GAP_ERROR, SKY_C_ELEMENT);
    expect(gap(1u, 0), SKY_C_GAP_ERROR, SKY_C_ELEMENT);
    expect(gap(1u, -1), SKY_C_OK, SKY_C_ELEMENT);
    expect(gap(1u, 1), SKY_C_GAP_ERROR, SKY_C_ELEMENT);
    expect(gap(2u, -1), SKY_C_GAP_ERROR, SKY_C_ELEMENT);
    e = gap(2u, 1);
    e.element = SKY_ELEMENT_BUMP;
    expect(e, SKY_C_GAP_ERROR, SKY_C_ELEMENT);
    expect(element_event(SKY_E_EXIT, SKY_ELEMENT_CONES), SKY_C_GAP_ERROR, SKY_C_ELEMENT);
    expect(gap(2u, 1), SKY_C_OK, SKY_C_ELEMENT);
    expect(element_event(SKY_E_EXIT, SKY_ELEMENT_CONES), SKY_C_OK, SKY_C_CRUISE);
    expect(element_event(SKY_E_ENTER, SKY_ELEMENT_CONES), SKY_C_REPEAT, SKY_C_CRUISE);
    pass_element(SKY_ELEMENT_RAMP, 1);
    expect(element_event(SKY_E_ENTER, SKY_ELEMENT_GRASS), SKY_C_ORDER, SKY_C_CRUISE);
}

static void test_event_freshness(void)
{
    sky_course_event_t e;

    reset();
    now = UINT32_MAX - 500u;
    seq = UINT32_MAX - 1u;
    e = event(SKY_E_START);
    e.t_us = now - 80000u;
    expect(e, SKY_C_OK, SKY_C_CRUISE);
    expect(e, SKY_C_DUPLICATE, SKY_C_CRUISE);

    e = element_event(SKY_E_ENTER, SKY_ELEMENT_GRASS);
    CHECK(e.seq == 0u, "test sequence wraps");
    e.t_us = now - 80001u;
    expect(e, SKY_C_STALE, SKY_C_CRUISE);
    e = element_event(SKY_E_ENTER, SKY_ELEMENT_GRASS);
    e.t_us = now + 1u;
    expect(e, SKY_C_STALE, SKY_C_CRUISE);
    e = element_event(SKY_E_ENTER, SKY_ELEMENT_GRASS);
    e.confirmed = 0u;
    expect(e, SKY_C_INVALID, SKY_C_CRUISE);
    e = element_event(SKY_E_ENTER, SKY_ELEMENT_GRASS);
    e.leg = 1u;
    expect(e, SKY_C_WRONG_LEG, SKY_C_CRUISE);
    e.leg = 0u;
    expect(e, SKY_C_DUPLICATE, SKY_C_CRUISE);
    e = element_event(SKY_E_ENTER, SKY_ELEMENT_GRASS);
    expect(e, SKY_C_OK, SKY_C_ELEMENT);
    e = element_event(SKY_E_EXIT, SKY_ELEMENT_GRASS);
    e.t_us = course.last_us - 1u;
    expect(e, SKY_C_STALE, SKY_C_ELEMENT);
    e = element_event(SKY_E_EXIT, SKY_ELEMENT_GRASS);
    e.seq = UINT32_MAX;
    expect(e, SKY_C_DUPLICATE, SKY_C_ELEMENT);
    expect(element_event(SKY_E_EXIT, SKY_ELEMENT_GRASS), SKY_C_OK, SKY_C_CRUISE);

    e = (sky_course_event_t){ .kind = SKY_E_STOP, .leg = 1u };
    now += 80001u;
    expect(e, SKY_C_OK, SKY_C_STOPPED);
    expect(event(SKY_E_START), SKY_C_ORDER, SKY_C_STOPPED);
}

static void prepare(void)
{
    reset();
    advance(SKY_E_START, SKY_C_CRUISE);
    pass_element(SKY_ELEMENT_RAMP, 1);
    pass_element(SKY_ELEMENT_BUMP, 1);
    advance(SKY_E_PREPARE, SKY_C_APPROACH);
}

static void test_turn(void)
{
    sky_course_event_t e;

    prepare();
    expect(event(SKY_E_TURN), SKY_C_ORDER, SKY_C_APPROACH);
    advance(SKY_E_BYPASS, SKY_C_RECOVER);
    expect(event(SKY_E_TURN), SKY_C_ORDER, SKY_C_RECOVER);
    advance(SKY_E_SLOW, SKY_C_TURN);
    e = event(SKY_E_TURN);
    e.leg = 1u;
    expect(e, SKY_C_WRONG_LEG, SKY_C_TURN);
    advance(SKY_E_TURN, SKY_C_ALIGN);
    e = event(SKY_E_ALIGN);
    e.leg = 0u;
    expect(e, SKY_C_WRONG_LEG, SKY_C_ALIGN);
    expect(runup(1000u, 1000u), SKY_C_ORDER, SKY_C_ALIGN);
    advance(SKY_E_ALIGN, SKY_C_APPROACH);
    expect(runup(999u, 1000u), SKY_C_SHORT, SKY_C_APPROACH);
    expect(element_event(SKY_E_ENTER, SKY_ELEMENT_GRASS), SKY_C_ORDER, SKY_C_APPROACH);
    advance(SKY_E_BYPASS, SKY_C_CRUISE);
    expect(element_event(SKY_E_ENTER, SKY_ELEMENT_RAMP), SKY_C_REPEAT, SKY_C_CRUISE);
}

static void test_flight_edges(void)
{
    prepare();
    expect(runup(999u, 1000u), SKY_C_SHORT, SKY_C_APPROACH);
    expect(runup(1000u, 0u), SKY_C_SHORT, SKY_C_APPROACH);
    expect(event(SKY_E_LIFTOFF), SKY_C_ORDER, SKY_C_APPROACH);
    expect(runup(1000u, 1000u), SKY_C_OK, SKY_C_RUNUP);
    advance(SKY_E_LIFTOFF, SKY_C_GLIDE);
    advance(SKY_E_CLEAR, SKY_C_OVER);
    advance(SKY_E_TOUCH, SKY_C_TOUCHDOWN);
    advance(SKY_E_BOUNCE, SKY_C_OVER);
    expect(event(SKY_E_STABLE), SKY_C_ORDER, SKY_C_OVER);
    advance(SKY_E_TOUCH, SKY_C_TOUCHDOWN);
    advance(SKY_E_STABLE, SKY_C_RECOVER);

    prepare();
    expect(runup(1000u, 1000u), SKY_C_OK, SKY_C_RUNUP);
    advance(SKY_E_LIFTOFF, SKY_C_GLIDE);
    expect(event(SKY_E_TOUCH), SKY_C_EARLY_TOUCH, SKY_C_STOPPED);
    CHECK(course.flight_mask == 0u, "early touchdown does not complete the crossing");
}

static void test_replay(void)
{
    sky_course_replay_t replay;
    uint32_t tick = UINT32_MAX - 10000u;

    sky_course_replay_init(&replay, tick);
    sky_course_replay_poll(&replay, tick + 19999u);
    CHECK(!replay.course.seen && replay.course.phase == SKY_C_OFF, "replay waits for the first tick");
    tick += 60000u;
    sky_course_replay_poll(&replay, tick);
    sky_course_replay_poll(&replay, tick);
    CHECK(replay.course.last_seq == 1u && replay.course.phase == SKY_C_CRUISE,
          "one late poll advances a single event");
    CHECK(replay.route.fix.valid && replay.route.fix.entry_index == 2u &&
          replay.route.fix.remaining_mm == 14000, "first distance includes the turn");
    unsigned entries = 0u;
    for (unsigned i = 0u; i < 100u && !replay.done && !replay.failed; ++i)
    {
        sky_route_fix_t prev = replay.route.fix;
        uint32_t events = replay.events;
        tick += 20000u;
        sky_course_replay_poll(&replay, tick);
        if (replay.events == events) { continue; }
        if (replay.event.kind == SKY_E_TURN) {
            CHECK(replay.route.leg == 1u && replay.route.fix.along_mm == 0u &&
                  replay.route.fix.remaining_mm == 23000, "return starts with its own distance");
        }
        if (replay.event.kind == SKY_E_ENTER || replay.event.kind == SKY_E_LIFTOFF) {
            sky_route_mark_t mark = replay.event.kind == SKY_E_ENTER ? SKY_R_ENTRY : SKY_R_FLIGHT;
            CHECK(prev.valid && prev.has_entry && prev.remaining_mm == 0 &&
                  replay.route.points[prev.entry_index].mark == mark, "arrival precedes independent evidence");
            ++entries;
        }
    }
    CHECK(entries == 6u && replay.events == 29u && replay.route.along_mm == 80000u &&
          replay.route.fix.result == SKY_R_INACTIVE, "six entries and final route progress");
    CHECK(replay.done && !replay.failed && replay.course.phase == SKY_C_FINISHED &&
          replay.course.completed_mask == 15u && replay.course.flight_mask == 3u,
          "replay finishes both flights and four elements across clock wrap");
    uint32_t last_seq = replay.course.last_seq;
    sky_course_replay_poll(&replay, tick + 20000u);
    CHECK(replay.done && !replay.failed && replay.course.phase == SKY_C_FINISHED &&
          replay.course.last_seq == last_seq, "completed replay stops producing events");
}

static void test_replay_uart(void)
{
    sky_course_replay_t r;
    uart_ok = 1u;
    sky_course_replay_init(&r, 0u);
    for (uint32_t us = 0u; us < 1500000u; us += 1000u) {
        sky_course_replay_poll(&r, us);
    }
    CHECK(r.done && !r.failed && !r.dropped && !r.remaining, "partial writes drained");
    CHECK(strstr(trace, "ROUTE leg=0 seg=0 s_mm=3000 lat_mm=100 entry=2 left_mm=11000\r\n") &&
          strstr(trace, "ROUTE leg=1 seg=0 s_mm=5000 lat_mm=0 entry=1 left_mm=18000\r\n") &&
          strstr(trace, "GAP LEFT\r\nGAP RIGHT\r\nGAP LEFT\r\n") &&
          strstr(trace, "TOUCH\r\nBOUNCE\r\nTOUCH\r\nSTABLE\r\nROUTE leg=0") &&
          strstr(trace, "SLOW\r\nTURN\r\nALIGN\r\nRUNUP\r\nROUTE leg=1") &&
          strstr(trace, "FINISH elements=4 flights=2\r\n"), "course trace");
    printf("%s", trace);
    sky_course_replay_init(&r, 0u);
    uart_full = 1u;
    for (uint32_t ms = 20u; ms < 1500u; ms += 20u) {
        sky_course_replay_poll(&r, ms * 1000u);
    }
    CHECK(r.done && !r.failed && r.dropped && !trace_used, "full UART cannot stall replay");
    uart_full = 0u;
    for (uint32_t us = 1500000u; us < 2500000u; us += 1000u) {
        sky_course_replay_poll(&r, us);
    }
    CHECK(strstr(trace, "FINISH elements=4 flights=2\r\n"), "terminal status repeated");
}

int main(void)
{
    uint8_t order[4];
    unsigned count = check_permutations(order, 0u, 0u);
    CHECKV(count == 96u, "all course permutations and crossing combinations", count);
    printf("Course combinations checked: %u\n", count);
    test_elements();
    test_event_freshness();
    test_turn();
    test_flight_edges();
    test_replay();
    test_replay_uart();
    return sky_test_result();
}
