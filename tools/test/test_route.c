#include "sky_test.h"
#include "code/mission/sky_route.h"
#include "code/common/sky_stamp.h"

static const sky_route_point_t outbound[] = {
    {    0,     0, SKY_R_VIA },
    { 6000,  8000, SKY_R_VIA },
    {16000,  8000, SKY_R_ENTRY },
    {16000, 14000, SKY_R_ENTRY },
    {24000, 14000, SKY_R_FLIGHT },
    {30000, 14000, SKY_R_VIA }
};

static const sky_route_point_t inbound[] = {
    {30000, 14000, SKY_R_VIA },
    {24000, 14000, SKY_R_FLIGHT },
    {16000, 14000, SKY_R_ENTRY },
    {16000,  8000, SKY_R_ENTRY },
    { 6000,  8000, SKY_R_VIA },
    {    0,     0, SKY_R_VIA }
};

static const uint8_t point_count = sizeof(outbound) / sizeof(outbound[0]);

static sky_fused_state_t position(uint32_t seq, uint32_t at_us, int32_t x_mm, int32_t y_mm)
{
    return (sky_fused_state_t){
        .seq = seq, .t_us = at_us, .valid_mask = SKY_VALID_POS, .x_mm = x_mm, .y_mm = y_mm
    };
}

static void expect(sky_route_t *r, const sky_course_t *course, const sky_fused_state_t *pos,
                   uint32_t now_us, sky_route_result_t expected)
{
    uint8_t segment = r->segment;
    uint32_t along = r->along_mm;
    sky_route_result_t actual = sky_route_update(r, course, pos, now_us);

    CHECKV(actual == expected, "route update result", actual);
    CHECK(r->fix.result == actual && r->fix.valid == (expected == SKY_R_OK), "fix reports update result");
    if (expected != SKY_R_OK)
    {
        CHECK(r->segment == segment && r->along_mm == along, "rejected fix preserves accepted progress");
        CHECK(!r->fix.has_entry && !r->fix.along_mm && !r->fix.lateral_mm && !r->fix.remaining_mm,
              "rejected fix clears observations");
    }
}

static void sample(sky_route_t *r, const sky_course_t *course, int32_t x_mm, int32_t y_mm,
                   uint32_t seq, sky_route_result_t result)
{
    sky_fused_state_t pos = position(seq, seq * 10000u, x_mm, y_mm);
    expect(r, course, &pos, pos.t_us, result);
}

static void check_fix(const sky_route_t *r, uint8_t segment, uint32_t along, int32_t lateral,
                      uint8_t entry, int32_t remaining)
{
    CHECKV(r->fix.segment == segment && r->fix.along_mm == along, "projection segment and distance", r->fix.along_mm);
    CHECKV(r->fix.lateral_mm == lateral, "signed lateral distance", r->fix.lateral_mm);
    CHECKV(r->fix.has_entry && r->fix.entry_index == entry && r->fix.remaining_mm == remaining,
           "entry and signed remaining distance", r->fix.remaining_mm);
}

static void test_polyline(void)
{
    sky_route_t r;
    const sky_course_t course = { .phase = SKY_C_CRUISE };

    CHECK(sky_route_init(&r, outbound, point_count, 0u), "initialize outbound polyline");
    sample(&r, &course, 2200, 2100, 1u, SKY_R_OK);
    check_fix(&r, 0u, 3000u, 500, 2u, 17000);
    sample(&r, &course, 1400, 2700, 2u, SKY_R_OK);
    check_fix(&r, 0u, 3000u, -500, 2u, 17000);
    sample(&r, &course, 4200, 5600, 3u, SKY_R_OK);
    sample(&r, &course, 8000, 8000, 4u, SKY_R_OK);
    check_fix(&r, 1u, 12000u, 0, 2u, 8000);
    sample(&r, &course, 7000, 7500, 5u, SKY_R_OK);
    check_fix(&r, 1u, 11000u, 500, 2u, 9000);
    sample(&r, &course, 12000, 8000, 6u, SKY_R_OK);
    sample(&r, &course, 16000, 9000, 7u, SKY_R_OK);
    check_fix(&r, 2u, 21000u, 0, 2u, -1000);
    sample(&r, &course, 16500, 13000, 8u, SKY_R_OK);
    check_fix(&r, 2u, 25000u, 500, 2u, -5000);
    sample(&r, &course, 20000, 14000, 9u, SKY_R_OK);
    check_fix(&r, 3u, 30000u, 0, 2u, -10000);
    CHECK(course.phase == SKY_C_CRUISE && !course.count && !course.completed_mask,
          "crossing entries does not confirm any course event");
}

static void test_overlap(void)
{
    sky_route_t out, back;
    sky_course_t course = { .phase = SKY_C_CRUISE };

    CHECK(sky_route_init(&out, outbound, point_count, 0u), "initialize overlapping outbound leg");
    CHECK(sky_route_init(&back, inbound, point_count, 1u), "initialize overlapping return leg");
    sample(&out, &course, 3000, 4000, 1u, SKY_R_OK);
    sample(&out, &course, 6000, 8000, 2u, SKY_R_OK);
    sample(&out, &course, 11000, 8000, 3u, SKY_R_OK);
    sample(&out, &course, 16000, 8000, 4u, SKY_R_OK);
    sample(&out, &course, 16000, 12500, 5u, SKY_R_OK);
    sample(&out, &course, 19000, 14000, 6u, SKY_R_OK);
    sample(&out, &course, 24000, 14000, 7u, SKY_R_OK);
    sample(&out, &course, 26000, 14500, 8u, SKY_R_OK);
    check_fix(&out, 4u, 36000u, -500, 2u, -16000);
    sample(&back, &course, 26000, 14500, 8u, SKY_R_WRONG_LEG);

    course.leg = 1u;
    course.phase = SKY_C_ALIGN;
    course.count = 2u;
    sample(&out, &course, 26000, 14500, 9u, SKY_R_WRONG_LEG);
    sample(&back, &course, 26000, 14500, 9u, SKY_R_OK);
    check_fix(&back, 0u, 4000u, 500, 1u, 2000);
    sample(&back, &course, 22000, 14000, 10u, SKY_R_OK);
    check_fix(&back, 1u, 8000u, 0, 1u, -2000);
}

static void test_bad_fixes(void)
{
    const sky_course_t course = { .phase = SKY_C_CRUISE };
    sky_route_t r;
    sky_fused_state_t pos = position(UINT32_MAX, UINT32_MAX - 50u, 0, 0);

    CHECK(sky_route_init(&r, outbound, point_count, 0u), "initialize freshness fixture");
    pos.valid_mask = SKY_VALID_HEADING;
    expect(&r, &course, &pos, 0u, SKY_R_NO_POS);
    pos.valid_mask = SKY_VALID_POS;
    expect(&r, &course, &pos, pos.t_us + SKY_AGE_CONTROL_MS * 1000u, SKY_R_OK);
    expect(&r, &course, &pos, pos.t_us + SKY_AGE_CONTROL_MS * 1000u + 1u, SKY_R_DUPLICATE);

    pos = position(0u, 20000u, 600, 800);
    expect(&r, &course, &pos, pos.t_us - 1u, SKY_R_STALE);
    expect(&r, &course, &pos, pos.t_us + 100u, SKY_R_OK);
    check_fix(&r, 0u, 1000u, 0, 2u, 19000);

    pos = position(UINT32_MAX - 1u, 20101u, 1200, 1600);
    expect(&r, &course, &pos, 20101u, SKY_R_DUPLICATE);
    pos = position(1u, 20101u - SKY_AGE_CONTROL_MS * 1000u - 1u, 1200, 1600);
    expect(&r, &course, &pos, 20101u, SKY_R_STALE);
    pos.t_us = 19999u;
    expect(&r, &course, &pos, 20101u, SKY_R_STALE);
    pos.t_us = 20000u;
    expect(&r, &course, &pos, 20101u, SKY_R_OK);
    check_fix(&r, 0u, 2000u, 0, 2u, 18000);
}

static void test_off_path_and_jump(void)
{
    const sky_course_t course = { .phase = SKY_C_CRUISE };
    sky_route_t r;

    CHECK(sky_route_init(&r, outbound, point_count, 0u), "initialize geometric rejection fixture");
    sample(&r, &course, 3600, 4800, 1u, SKY_R_JUMP);
    sample(&r, &course, -1200, -1600, 2u, SKY_R_OFF_PATH);
    sample(&r, &course, 3000, 4000, 3u, SKY_R_OK);
    sample(&r, &course, 4200, 3100, 4u, SKY_R_OK);
    check_fix(&r, 0u, 5000u, 1500, 2u, 15000);
    sample(&r, &course, 4280, 3040, 5u, SKY_R_OFF_PATH);
    sample(&r, &course, 11000, 8000, 6u, SKY_R_JUMP);
    sample(&r, &course, 16000, 14000, 7u, SKY_R_OFF_PATH);
    sample(&r, &course, 5400, 7200, 7u, SKY_R_OK);
    check_fix(&r, 0u, 9000u, 0, 2u, 11000);
}

static void apply(sky_course_t *course, sky_course_kind_t kind, uint8_t element)
{
    sky_course_event_t event = {
        .seq = course->last_seq + 1u, .t_us = course->last_us + 2000u,
        .kind = kind, .confirmed = 1u, .leg = course->leg, .element = element
    };

    if (element == SKY_ELEMENT_CONES)
        event.gaps = 2u;
    CHECK(sky_course_apply(course, &event, event.t_us) == SKY_C_OK, "apply confirmed course event");
}

static void pass(sky_course_t *course, uint8_t element)
{
    if (element == SKY_ELEMENT_CONES)
    {
        sky_course_event_t event = {
            .seq = course->last_seq + 1u, .t_us = course->last_us + 2000u,
            .kind = SKY_E_GAP, .confirmed = 1u, .leg = course->leg, .element = element,
            .gap = 1u, .side = -1
        };

        CHECK(sky_course_apply(course, &event, event.t_us) == SKY_C_OK, "confirm gap 1");
        ++event.seq;
        event.t_us += 2000u;
        event.gap = 2u;
        event.side = 1;
        CHECK(sky_course_apply(course, &event, event.t_us) == SKY_C_OK, "confirm gap 2");
    }
    apply(course, SKY_E_EXIT, element);
}

static void test_course_progress(const uint8_t order[4])
{
    sky_course_t course;
    sky_route_t out, back;

    sky_course_reset(&course);
    CHECK(sky_route_init(&out, outbound, point_count, 0u), "initialize outbound course fixture");
    CHECK(sky_route_init(&back, inbound, point_count, 1u), "initialize return course fixture");
    sample(&out, &course, 0, 0, 1u, SKY_R_INACTIVE);
    apply(&course, SKY_E_START, SKY_ELEMENT_NONE);
    sample(&out, &course, 0, 0, 2u, SKY_R_OK);
    check_fix(&out, 0u, 0u, 0, 2u, 20000);
    apply(&course, SKY_E_ENTER, order[0]);
    sample(&out, &course, 0, 0, 3u, SKY_R_OK);
    check_fix(&out, 0u, 0u, 0, 3u, 26000);
    pass(&course, order[0]);
    sample(&out, &course, 0, 0, 4u, SKY_R_OK);
    check_fix(&out, 0u, 0u, 0, 3u, 26000);
    apply(&course, SKY_E_ENTER, order[1]);
    sample(&out, &course, 0, 0, 5u, SKY_R_OK);
    check_fix(&out, 0u, 0u, 0, 4u, 34000);
    pass(&course, order[1]);
    sample(&out, &course, 0, 0, 6u, SKY_R_OK);
    check_fix(&out, 0u, 0u, 0, 4u, 34000);
    apply(&course, SKY_E_PREPARE, SKY_ELEMENT_NONE);
    sample(&out, &course, 0, 0, 7u, SKY_R_OK);
    check_fix(&out, 0u, 0u, 0, 4u, 34000);
    apply(&course, SKY_E_BYPASS, SKY_ELEMENT_NONE);
    apply(&course, SKY_E_SLOW, SKY_ELEMENT_NONE);
    apply(&course, SKY_E_TURN, SKY_ELEMENT_NONE);
    sample(&back, &course, 30000, 14000, 8u, SKY_R_OK);
    check_fix(&back, 0u, 0u, 0, 1u, 6000);
    apply(&course, SKY_E_ALIGN, SKY_ELEMENT_NONE);
    sample(&back, &course, 30000, 14000, 9u, SKY_R_OK);
    check_fix(&back, 0u, 0u, 0, 1u, 6000);
    apply(&course, SKY_E_BYPASS, SKY_ELEMENT_NONE);
    sample(&back, &course, 30000, 14000, 10u, SKY_R_OK);
    check_fix(&back, 0u, 0u, 0, 2u, 14000);
    apply(&course, SKY_E_ENTER, order[2]);
    sample(&back, &course, 30000, 14000, 11u, SKY_R_OK);
    check_fix(&back, 0u, 0u, 0, 3u, 20000);
    pass(&course, order[2]);
    apply(&course, SKY_E_ENTER, order[3]);
    sample(&back, &course, 30000, 14000, 12u, SKY_R_OK);
    CHECK(!back.fix.has_entry && !back.fix.remaining_mm, "last confirmed entry leaves no next entry");
    pass(&course, order[3]);
    sample(&back, &course, 30000, 14000, 13u, SKY_R_OK);
    CHECK(!back.fix.has_entry && !back.fix.remaining_mm && course.completed_mask == 0x0fu,
          "four confirmed exits complete the elements");
    apply(&course, SKY_E_FINISH, SKY_ELEMENT_NONE);
    sample(&back, &course, 30000, 14000, 14u, SKY_R_INACTIVE);
}

static void test_bad_map(void)
{
    const sky_course_t course = { .phase = SKY_C_CRUISE };
    sky_route_point_t points[sizeof(outbound) / sizeof(outbound[0])];
    sky_route_t r;

    CHECK(sky_route_init(&r, outbound, point_count, 0u), "initialize before replacing the map");
    sample(&r, &course, 600, 800, 1u, SKY_R_OK);
    CHECK(!sky_route_init(&r, NULL, point_count, 0u), "reject absent point array");
    CHECK(!r.count && !r.seen && !r.along_mm, "failed initialization clears previous route progress");
    sample(&r, &course, 600, 800, 2u, SKY_R_BAD_MAP);
    CHECK(!sky_route_init(&r, outbound, 1u, 0u), "reject short map");
    CHECK(!sky_route_init(&r, outbound, SKY_ROUTE_MAX_POINTS + 1u, 0u), "reject oversized map");
    CHECK(!sky_route_init(&r, outbound, point_count, 2u), "reject invalid leg");
    CHECK(!sky_route_init(&r, inbound, point_count, 0u), "reject incorrect order of entry marks");

    for (uint8_t i = 0; i < point_count; ++i)
        points[i] = outbound[i];
    points[0].mark = SKY_R_ENTRY;
    CHECK(!sky_route_init(&r, points, point_count, 0u), "start point must be VIA");
    points[0] = outbound[0];
    points[1] = points[0];
    CHECK(!sky_route_init(&r, points, point_count, 0u), "reject zero length segment");
    points[1] = outbound[1];
    points[1].x_mm = SKY_ROUTE_LIMIT_MM + 1;
    CHECK(!sky_route_init(&r, points, point_count, 0u), "reject coordinates outside usable field");
    points[1] = outbound[1];
    points[1].mark = (sky_route_mark_t)3;
    CHECK(!sky_route_init(&r, points, point_count, 0u), "reject undefined point mark");
    points[1] = outbound[1];
    points[3].mark = SKY_R_VIA;
    CHECK(!sky_route_init(&r, points, point_count, 0u), "reject missing entry");
    points[3] = outbound[3];
    points[5].mark = SKY_R_ENTRY;
    CHECK(!sky_route_init(&r, points, point_count, 0u), "reject extra entry");
}

int main(void)
{
    const uint8_t order_a[] = {SKY_ELEMENT_CONES, SKY_ELEMENT_GRASS, SKY_ELEMENT_RAMP, SKY_ELEMENT_BUMP};
    const uint8_t order_b[] = {SKY_ELEMENT_BUMP, SKY_ELEMENT_RAMP, SKY_ELEMENT_GRASS, SKY_ELEMENT_CONES};

    puts("== V0.15 polyline route projection and course progress ==");
    test_polyline();
    test_overlap();
    test_bad_fixes();
    test_off_path_and_jump();
    test_course_progress(order_a);
    test_course_progress(order_b);
    test_bad_map();
    return sky_test_result();
}
