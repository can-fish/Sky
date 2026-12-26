#include "code/mission/sky_dispatch.h"
#include <assert.h>

#define STEP_US 5000u
#define APPROACH_TIMEOUT_US 3000000u
#define GLIDE_TIMEOUT_US 5000000u
#define OUTBOUND_MM 14000u
#define RETURN_MM 11000u

typedef struct {
    sky_dispatch_t dispatch;
    sky_course_t course;
    sky_dispatch_input_t input;
    uint32_t now_us;
} dispatch_fixture_t;

static void mark(dispatch_fixture_t *t, sky_course_kind_t kind, uint8_t element)
{
    sky_course_event_t event = {
        .seq = t->course.last_seq + 1u, .t_us = t->now_us, .kind = kind,
        .confirmed = 1u, .leg = t->course.leg, .element = element
    };
    sky_course_result_t result = sky_course_apply(&t->course, &event, t->now_us);

    assert(result == SKY_C_OK);
}

static void tick(dispatch_fixture_t *t, sky_course_phase_t phase)
{
    uint8_t active;

    t->now_us += STEP_US;
    t->input.t_us = t->now_us;
    t->input.leg = t->course.leg;
    active = sky_dispatch_step(&t->dispatch, &t->course, &t->input, t->now_us);
    assert(active && t->course.phase == phase);
}

static void assert_no_drive(const dispatch_fixture_t *t)
{
    assert(t->dispatch.out.target_mm_s == 0);
    assert(!t->dispatch.out.drive && !t->dispatch.out.track);
}

static void assert_glide(const dispatch_fixture_t *t)
{
    assert(t->dispatch.out.wing == SKY_WING_GLIDE);
    assert_no_drive(t);
}

static void assert_stopped(const dispatch_fixture_t *t, uint8_t active)
{
    assert(!active && t->course.phase == SKY_C_STOPPED);
    assert(t->dispatch.out.wing == SKY_WING_NEUTRAL);
    assert_no_drive(t);
}

static void stop_on_next_tick(dispatch_fixture_t *t)
{
    t->now_us += STEP_US;
    t->input.t_us = t->now_us;
    t->input.leg = t->course.leg;
    assert_stopped(t, sky_dispatch_step(&t->dispatch, &t->course, &t->input, t->now_us));
}

static void prepare(dispatch_fixture_t *t)
{
    *t = (dispatch_fixture_t){0};
    t->now_us = UINT32_MAX - 1000000u;
    sky_course_reset(&t->course);
    mark(t, SKY_E_START, SKY_ELEMENT_NONE);
    mark(t, SKY_E_ENTER, SKY_ELEMENT_RAMP);
    mark(t, SKY_E_EXIT, SKY_ELEMENT_RAMP);
    mark(t, SKY_E_ENTER, SKY_ELEMENT_BUMP);
    mark(t, SKY_E_EXIT, SKY_ELEMENT_BUMP);
    t->input.contact = 1u;
    t->input.ground_ref_mm_s = 2000;
    tick(t, SKY_C_CRUISE);
    assert(t->dispatch.out.drive && t->dispatch.out.track);
    assert(t->dispatch.out.target_mm_s == t->input.ground_ref_mm_s);
    t->input.prepare = 1u;
    tick(t, SKY_C_APPROACH);
    t->input.prepare = 0u;
}

static void request_runup(dispatch_fixture_t *t, uint32_t available_mm, uint32_t required_mm)
{
    t->input.aligned = 1u;
    t->input.wing_ready = 1u;
    t->input.available_mm = available_mm;
    t->input.required_mm = required_mm;
}

static void launch(dispatch_fixture_t *t, uint32_t required_mm)
{
    request_runup(t, required_mm, required_mm);
    t->input.aligned = 0u;
    tick(t, SKY_C_APPROACH);
    t->input.aligned = 1u;
    t->input.wing_ready = 0u;
    tick(t, SKY_C_APPROACH);
    t->input.wing_ready = 1u;
    tick(t, SKY_C_RUNUP);
    assert(t->dispatch.out.wing == SKY_WING_RUNUP);

    t->input.launch_ok = 1u;
    tick(t, SKY_C_RUNUP);
    assert(t->dispatch.out.wing == SKY_WING_RUNUP);
    t->input.launch_window = 1u;
    tick(t, SKY_C_RUNUP);
    assert(t->dispatch.out.wing == SKY_WING_LAUNCH);
    t->input.wing_ready = 0u;
    tick(t, SKY_C_RUNUP);
    assert(t->dispatch.out.wing == SKY_WING_LAUNCH);
    t->input.wing_ready = 1u;
    t->input.contact = 0u;
    t->input.airborne = 1u;
    tick(t, SKY_C_GLIDE);
    assert_glide(t);
}

static void land_after_bounce(dispatch_fixture_t *t, sky_course_phase_t next)
{
    uint8_t bit = (uint8_t)(1u << t->course.leg);
    uint8_t prior_flights = t->course.flight_mask;

    assert(t->dispatch.launch_mask & bit);
    assert(!(t->dispatch.clear_mask & bit) && !(t->dispatch.stable_mask & bit));
    tick(t, SKY_C_GLIDE);
    assert_glide(t);
    t->input.cleared = 1u;
    tick(t, SKY_C_OVER);
    assert(t->dispatch.clear_mask & bit);
    assert_glide(t);
    t->input.airborne = 0u;
    t->input.contact = 1u;
    tick(t, SKY_C_TOUCHDOWN);
    assert_glide(t);
    tick(t, SKY_C_TOUCHDOWN);
    assert_glide(t);

    t->input.contact = 0u;
    t->input.airborne = 1u;
    tick(t, SKY_C_OVER);
    assert_glide(t);
    t->input.stable = 1u;
    tick(t, SKY_C_OVER);
    assert_glide(t);
    assert(t->course.flight_mask == prior_flights && !(t->dispatch.stable_mask & bit));

    t->input.stable = 0u;
    t->input.airborne = 0u;
    t->input.contact = 1u;
    tick(t, SKY_C_TOUCHDOWN);
    assert_glide(t);
    t->input.stable = 1u;
    tick(t, next);
    assert(t->course.flight_mask == (prior_flights | bit));
    assert(t->dispatch.stable_mask & bit);
    assert(t->dispatch.out.drive && t->dispatch.out.track && t->dispatch.out.target_mm_s > 0);
}

static void return_approach(dispatch_fixture_t *t)
{
    t->input = (sky_dispatch_input_t){ .contact = 1u, .slow = 1u, .ground_ref_mm_s = 2000 };
    tick(t, SKY_C_TURN);
    t->input.slow = 0u;
    t->input.turned = 1u;
    tick(t, SKY_C_ALIGN);
    assert(t->course.leg == 1u);
    t->input.turned = 0u;
    t->input.aligned = 1u;
    tick(t, SKY_C_APPROACH);
}

static void test_runup_margins(void)
{
    dispatch_fixture_t t, return_leg;

    prepare(&t);
    request_runup(&t, OUTBOUND_MM - 1u, OUTBOUND_MM);
    stop_on_next_tick(&t);
    assert(t.course.result == SKY_C_SHORT);
    assert(!t.dispatch.launch_mask && !t.course.flight_mask);

    prepare(&t);
    launch(&t, OUTBOUND_MM);
    land_after_bounce(&t, SKY_C_RECOVER);
    return_approach(&t);
    return_leg = t;

    request_runup(&t, RETURN_MM - 1u, RETURN_MM);
    stop_on_next_tick(&t);
    assert(t.course.flight_mask == 1u && t.dispatch.launch_mask == 1u);

    t = return_leg;
    request_runup(&t, RETURN_MM, 0u);
    stop_on_next_tick(&t);
    assert(t.course.flight_mask == 1u && t.dispatch.launch_mask == 1u);

    t = return_leg;
    launch(&t, RETURN_MM);
    land_after_bounce(&t, SKY_C_CRUISE);
    assert(t.course.flight_mask == 3u && !t.course.bypass_mask);
    assert(t.dispatch.launch_mask == 3u && t.dispatch.clear_mask == 3u &&
           t.dispatch.stable_mask == 3u);
}

static void test_flight_failure(void)
{
    dispatch_fixture_t t;

    prepare(&t);
    request_runup(&t, OUTBOUND_MM, OUTBOUND_MM);
    tick(&t, SKY_C_RUNUP);
    t.input.launch_window = 1u;
    stop_on_next_tick(&t);
    assert(!t.dispatch.launch_mask && !t.course.flight_mask);

    prepare(&t);
    request_runup(&t, OUTBOUND_MM, OUTBOUND_MM);
    tick(&t, SKY_C_RUNUP);
    t.input.launch_window = 1u;
    t.input.launch_ok = 1u;
    t.input.airborne = 1u;
    t.input.contact = 0u;
    stop_on_next_tick(&t);
    assert(!t.dispatch.launch_mask && !t.course.flight_mask);

    prepare(&t);
    launch(&t, OUTBOUND_MM);
    t.input.contact = 1u;
    t.input.airborne = 0u;
    stop_on_next_tick(&t);
    assert(t.course.result == SKY_C_EARLY_TOUCH);
    assert(!t.course.flight_mask);
    assert(t.dispatch.launch_mask == 1u && !t.dispatch.clear_mask && !t.dispatch.stable_mask);
    t.input.contact = 0u;
    t.input.airborne = 1u;
    t.input.cleared = 1u;
    stop_on_next_tick(&t);
}

static void test_input_age_and_direction(void)
{
    dispatch_fixture_t t;
    uint8_t active;

    prepare(&t);
    t.now_us += STEP_US;
    t.input.t_us = t.now_us - 20000u;
    active = sky_dispatch_step(&t.dispatch, &t.course, &t.input, t.now_us);
    assert(active && t.course.phase == SKY_C_APPROACH);
    --t.input.t_us;
    assert_stopped(&t, sky_dispatch_step(&t.dispatch, &t.course, &t.input, t.now_us));

    prepare(&t);
    t.now_us += STEP_US;
    t.input.t_us = t.now_us;
    t.input.leg = 1u;
    request_runup(&t, OUTBOUND_MM, OUTBOUND_MM);
    assert_stopped(&t, sky_dispatch_step(&t.dispatch, &t.course, &t.input, t.now_us));
    assert(!t.dispatch.launch_mask && !t.course.flight_mask);
}

static void test_timeout(void)
{
    dispatch_fixture_t t;

    prepare(&t);
    for (unsigned i = 0u; i < APPROACH_TIMEOUT_US / STEP_US; ++i)
        tick(&t, SKY_C_APPROACH);
    stop_on_next_tick(&t);
    assert(!t.dispatch.launch_mask && !t.course.flight_mask);

    prepare(&t);
    launch(&t, OUTBOUND_MM);
    for (unsigned i = 0u; i < GLIDE_TIMEOUT_US / STEP_US; ++i) {
        tick(&t, SKY_C_GLIDE);
        assert_glide(&t);
    }
    t.input.cleared = 1u;
    stop_on_next_tick(&t);
    assert(t.dispatch.launch_mask == 1u && !t.dispatch.clear_mask && !t.course.flight_mask);
}

void test_dispatch(void)
{
    test_runup_margins();
    test_flight_failure();
    test_input_age_and_direction();
    test_timeout();
}
