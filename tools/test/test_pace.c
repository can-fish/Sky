#include "code/common/sky_stamp.h"
#include "code/mission/sky_pace.h"
#include <assert.h>
#include <stddef.h>

#define ENTRY_MM 20000
#define TICK_US 20000u
#define CRUISE_MM_S 2000

static const sky_route_point_t outbound[] = {
    {0, 0, SKY_R_VIA}, {ENTRY_MM, 0, SKY_R_ENTRY},
    {30000, 0, SKY_R_ENTRY}, {40000, 0, SKY_R_FLIGHT}
};

typedef struct {
    sky_pace_t pace;
    sky_course_t course;
    sky_route_t route;
    sky_fused_state_t fused;
} pace_fixture_t;

static void sample(pace_fixture_t *t, int32_t x_mm, int32_t speed_mm_s,
                   const sky_vision_obs_t *obs)
{
    sky_route_result_t result;

    t->fused.seq++;
    t->fused.t_us += TICK_US;
    t->fused.x_mm = x_mm;
    t->fused.v_mm_s = speed_mm_s;
    result = sky_route_update(&t->route, &t->course, &t->fused, t->fused.t_us);
    assert(result == SKY_R_OK);
    sky_pace_update(&t->pace, &t->course, &t->route, &t->fused, obs, t->fused.t_us);
}

static sky_vision_obs_t next_observation(const pace_fixture_t *t, uint8_t element)
{
    return (sky_vision_obs_t){
        .seq = t->fused.seq + 1u, .t_capture_us = t->fused.t_us + TICK_US,
        .valid = 1u, .quality = 70u, .element = element
    };
}

static void observe(pace_fixture_t *t, int32_t x_mm, int32_t speed_mm_s, uint8_t element)
{
    sky_vision_obs_t obs = next_observation(t, element);
    sample(t, x_mm, speed_mm_s, &obs);
}

static void setup(pace_fixture_t *t)
{
    uint8_t valid;

    *t = (pace_fixture_t){0};
    t->course.phase = SKY_C_CRUISE;
    t->fused.valid_mask = SKY_VALID_POS | SKY_VALID_HEADING | SKY_VALID_SPEED;
    valid = sky_route_init(&t->route, outbound, sizeof(outbound) / sizeof(outbound[0]), 0u);
    assert(valid);
    for (int32_t x_mm = 0; x_mm <= 15000; x_mm += 5000)
        sample(t, x_mm, CRUISE_MM_S, NULL);
    for (unsigned i = 0; i < 140u; ++i)
        sample(t, 15000, CRUISE_MM_S, NULL);
    assert(t->pace.phase == SKY_PACE_CRUISE);
    assert(t->pace.ref.v_mm_s == CRUISE_MM_S);
}

static void check_element(uint8_t element, int32_t target_mm_s, int32_t lead_mm)
{
    pace_fixture_t t;
    int32_t approach_x = ENTRY_MM - lead_mm;
    int32_t previous;

    setup(&t);
    for (unsigned i = 0; i < 3u; ++i)
        observe(&t, 15000, CRUISE_MM_S, element);
    observe(&t, approach_x - 1, CRUISE_MM_S, element);
    assert(t.pace.phase == SKY_PACE_CRUISE);
    observe(&t, approach_x, CRUISE_MM_S, element);
    assert(t.pace.phase == SKY_PACE_APPROACH);
    assert(t.pace.lead_mm == lead_mm && !t.pace.late);
    assert(t.pace.element == element);
    assert(t.pace.ref.v_mm_s >= CRUISE_MM_S - 15 && t.pace.ref.v_mm_s <= CRUISE_MM_S + 15);

    previous = t.pace.ref.v_mm_s;
    sample(&t, approach_x, CRUISE_MM_S, NULL);
    if (target_mm_s > CRUISE_MM_S)
        assert(t.pace.ref.v_mm_s > previous && t.pace.ref.v_mm_s <= previous + 15);
    else
        assert(t.pace.ref.v_mm_s < previous && t.pace.ref.v_mm_s >= previous - 15);

    t.course.phase = SKY_C_ELEMENT;
    t.course.element = element;
    for (unsigned i = 0; i < 60u; ++i) {
        observe(&t, ENTRY_MM, target_mm_s, SKY_ELEMENT_NONE);
        assert(t.pace.phase == SKY_PACE_HOLD && t.pace.element == element);
    }
    assert(t.pace.ref.v_mm_s == target_mm_s);
    for (unsigned i = 0; i < 3u; ++i) {
        uint8_t next = element == SKY_ELEMENT_RAMP ? SKY_ELEMENT_BUMP : SKY_ELEMENT_RAMP;
        observe(&t, ENTRY_MM + 500, target_mm_s + 200, next);
        assert(t.pace.phase == SKY_PACE_HOLD && t.pace.element == element);
        assert(t.pace.ref.v_mm_s == target_mm_s);
    }

    t.course.phase = SKY_C_CRUISE;
    t.course.element = SKY_ELEMENT_NONE;
    t.course.completed_mask = (uint8_t)(1u << (element - 1u));
    t.course.count = 1u;
    sample(&t, ENTRY_MM + 1000, target_mm_s, NULL);
    assert(t.pace.phase == SKY_PACE_RECOVER);
    assert(t.pace.ref.v_mm_s >= target_mm_s - 15 && t.pace.ref.v_mm_s <= target_mm_s + 15);
    for (unsigned i = 0; i < 60u; ++i)
        sample(&t, ENTRY_MM + 1000, CRUISE_MM_S, NULL);
    assert(t.pace.phase == SKY_PACE_CRUISE);
    assert(t.pace.ref.v_mm_s == CRUISE_MM_S);
}

static void test_measured_speed_and_late_detection(void)
{
    pace_fixture_t t;
    const int32_t x_mm = 17500;

    setup(&t);
    for (unsigned i = 0; i < 3u; ++i)
        observe(&t, 15000, CRUISE_MM_S, SKY_ELEMENT_BUMP);
    sample(&t, x_mm, CRUISE_MM_S, NULL);
    assert(t.pace.phase == SKY_PACE_CRUISE);
    sample(&t, x_mm, 2300, NULL);
    assert(t.pace.phase == SKY_PACE_APPROACH);
    assert(t.pace.lead_mm == 3260 && !t.pace.late);
    sample(&t, x_mm, CRUISE_MM_S, NULL);
    assert(t.pace.phase == SKY_PACE_APPROACH && t.pace.lead_mm == 3260);

    setup(&t);
    for (unsigned i = 0; i < 3u; ++i)
        observe(&t, ENTRY_MM - 1000, CRUISE_MM_S, SKY_ELEMENT_RAMP);
    assert(t.pace.phase == SKY_PACE_APPROACH && t.pace.late);
    assert(t.pace.ref.v_mm_s <= CRUISE_MM_S);
    int32_t previous = t.pace.ref.v_mm_s;
    sample(&t, ENTRY_MM - 900, CRUISE_MM_S, NULL);
    assert(t.pace.ref.v_mm_s <= previous);
    t.course.phase = SKY_C_ELEMENT;
    t.course.element = SKY_ELEMENT_RAMP;
    for (unsigned i = 0; i < 5u; ++i) {
        sample(&t, ENTRY_MM, CRUISE_MM_S, NULL);
        assert(t.pace.phase == SKY_PACE_HOLD && t.pace.late && t.pace.ref.v_mm_s <= previous);
    }
}

static void test_unconfirmed_entry(void)
{
    pace_fixture_t t;
    sky_vision_obs_t obs;

    setup(&t);
    obs = next_observation(&t, SKY_ELEMENT_RAMP);
    sample(&t, 15000, CRUISE_MM_S, &obs);
    sample(&t, 15000, CRUISE_MM_S, &obs);
    sample(&t, 15000, CRUISE_MM_S, &obs);
    sample(&t, ENTRY_MM - 100, CRUISE_MM_S, NULL);
    assert(t.pace.phase == SKY_PACE_CAUTION && t.pace.goal_mm_s <= 1300);
    sample(&t, ENTRY_MM + 300, CRUISE_MM_S, NULL);
    assert(t.pace.phase == SKY_PACE_CAUTION);
    sample(&t, ENTRY_MM + 301, CRUISE_MM_S, NULL);
    assert(t.pace.phase == SKY_PACE_STOP && t.pace.ref.v_mm_s == 0);
}

static void test_vision_expiry_and_conflict(void)
{
    pace_fixture_t t;
    const int32_t x_mm = ENTRY_MM - 2000;

    setup(&t);
    for (unsigned i = 0; i < 3u; ++i)
        observe(&t, x_mm, CRUISE_MM_S, SKY_ELEMENT_BUMP);
    assert(t.pace.phase == SKY_PACE_APPROACH);
    for (unsigned i = 0; i < SKY_AGE_VISION_MS * 1000u / TICK_US; ++i) {
        sample(&t, x_mm, CRUISE_MM_S, NULL);
        assert(t.pace.phase == SKY_PACE_APPROACH && t.pace.element == SKY_ELEMENT_BUMP);
    }
    sample(&t, x_mm, CRUISE_MM_S, NULL);
    assert(t.pace.phase == SKY_PACE_CAUTION && t.pace.element == SKY_ELEMENT_NONE);

    for (unsigned i = 0; i < 3u; ++i)
        observe(&t, x_mm, CRUISE_MM_S, SKY_ELEMENT_BUMP);
    assert(t.pace.phase == SKY_PACE_APPROACH);
    observe(&t, x_mm, CRUISE_MM_S, SKY_ELEMENT_RAMP);
    assert(t.pace.phase == SKY_PACE_CAUTION && t.pace.element == SKY_ELEMENT_NONE);
    sky_vision_obs_t obs = next_observation(&t, SKY_ELEMENT_RAMP);
    obs.quality = 69u;
    sample(&t, x_mm, CRUISE_MM_S, &obs);
    observe(&t, x_mm, CRUISE_MM_S, SKY_ELEMENT_RAMP);
    observe(&t, x_mm, CRUISE_MM_S, SKY_ELEMENT_RAMP);
    assert(t.pace.phase == SKY_PACE_CAUTION && t.pace.element == SKY_ELEMENT_NONE);
    observe(&t, x_mm, CRUISE_MM_S, SKY_ELEMENT_RAMP);
    assert(t.pace.phase == SKY_PACE_APPROACH && t.pace.element == SKY_ELEMENT_RAMP);
}

static void test_invalid_input(void)
{
    pace_fixture_t t;

    setup(&t);
    sky_pace_update(&t.pace, &t.course, &t.route, &t.fused, NULL,
                    t.fused.t_us + SKY_AGE_CONTROL_MS * 1000u);
    assert(t.pace.phase == SKY_PACE_CRUISE);
    sky_pace_update(&t.pace, &t.course, &t.route, &t.fused, NULL,
                    t.fused.t_us + SKY_AGE_CONTROL_MS * 1000u + 1u);
    assert(t.pace.phase == SKY_PACE_STOP && t.pace.ref.v_mm_s == 0);

    setup(&t);
    t.fused.valid_mask &= (uint8_t)~SKY_VALID_SPEED;
    sample(&t, 15000, CRUISE_MM_S, NULL);
    assert(t.pace.phase == SKY_PACE_STOP && t.pace.ref.v_mm_s == 0);

    setup(&t);
    t.course.phase = SKY_C_RUNUP;
    sample(&t, 15000, CRUISE_MM_S, NULL);
    assert(t.pace.phase == SKY_PACE_STOP && t.pace.ref.v_mm_s == 0);
}

void test_pace_policy(void)
{
    check_element(SKY_ELEMENT_RAMP, 2600, 2760);
    check_element(SKY_ELEMENT_BUMP, 1300, 2340);
    check_element(SKY_ELEMENT_GRASS, 2200, 1400);
    check_element(SKY_ELEMENT_CONES, 1600, 1760);
    test_unconfirmed_entry();
    test_vision_expiry_and_conflict();
    test_invalid_input();
    test_measured_speed_and_late_detection();
}
