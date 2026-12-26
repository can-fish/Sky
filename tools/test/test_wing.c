#include "code/control/sky_wing.h"
#include "code/common/sky_stamp.h"
#include <assert.h>

#define FEEDBACK_AGE_US (SKY_AGE_CONTROL_MS * 1000u)

typedef struct {
    sky_wing_t wing;
    sky_wing_feedback_t feedback;
    uint32_t now_us;
} wing_fixture_t;

static wing_fixture_t fixture(const sky_wing_config_t *config, int32_t servo_mdeg)
{
    wing_fixture_t t = {
        .feedback = { .seq = UINT32_MAX, .t_us = UINT32_MAX - SKY_WING_PERIOD_US / 2u,
                      .servo_mdeg = servo_mdeg, .valid = 1u },
        .now_us = UINT32_MAX - SKY_WING_PERIOD_US / 2u
    };

    assert(sky_wing_init(&t.wing, config));
    assert(!t.wing.ready);
    return t;
}

static uint8_t step(wing_fixture_t *t, sky_wing_intent_t intent)
{
    return sky_wing_step(&t->wing, intent, &t->feedback, t->now_us);
}

static void new_sample(wing_fixture_t *t, uint32_t elapsed_us, int32_t servo_mdeg)
{
    t->now_us += elapsed_us;
    t->feedback.t_us = t->now_us;
    t->feedback.servo_mdeg = servo_mdeg;
    ++t->feedback.seq;
}

static void tick(wing_fixture_t *t, sky_wing_intent_t intent, int32_t servo_mdeg)
{
    new_sample(t, SKY_WING_PERIOD_US, servo_mdeg);
    assert(step(t, intent));
    assert(t->wing.enabled && t->wing.fault == SKY_WING_OK);
}

static void assert_fault(wing_fixture_t *t, sky_wing_intent_t intent, sky_wing_fault_t fault)
{
    assert(!step(t, intent));
    assert(t->wing.fault == fault && !t->wing.ready && !t->wing.enabled);
}

static void test_calibration(void)
{
    const int32_t wing_mdeg[] = { -12000, -5500, 1000, 8500, 16000 };
    const int32_t servo_mdeg[] = { -22000, -10000, 2000, 9500, 17000 };
    sky_wing_config_t config = sky_wing_demo;

    config.wing_mdeg[1] = 1000;
    for (unsigned i = 0u; i < 5u; ++i)
        config.target_mdeg[i] = wing_mdeg[i];

    for (int32_t direction = 1; direction >= -1; direction -= 2) {
        config.servo_mdeg[0] = direction * servo_mdeg[0];
        config.servo_mdeg[1] = direction * servo_mdeg[2];
        config.servo_mdeg[2] = direction * servo_mdeg[4];
        for (unsigned i = 0u; i < 5u; ++i) {
            wing_fixture_t t = fixture(&config, direction * servo_mdeg[i]);
            sky_wing_intent_t intent = (sky_wing_intent_t)i;

            assert(step(&t, intent));
            assert(t.wing.servo_cmd_mdeg == direction * servo_mdeg[i]);
            assert(t.wing.actual_mdeg == wing_mdeg[i]);
            assert(t.wing.goal_mdeg == wing_mdeg[i]);
            assert(t.wing.cmd_mdeg == wing_mdeg[i]);
        }

        wing_fixture_t t = fixture(&config, direction * servo_mdeg[2]);
        assert(step(&t, SKY_WING_GLIDE));
        for (unsigned i = 0u; i < 80u && !t.wing.ready; ++i)
            tick(&t, SKY_WING_GLIDE, t.wing.servo_cmd_mdeg);
        assert(t.wing.ready && t.wing.servo_cmd_mdeg == direction * servo_mdeg[4]);
    }
}

static void test_invalid_calibration(void)
{
    sky_wing_config_t config = sky_wing_demo;
    sky_wing_t wing;

    config.wing_mdeg[1] = config.wing_mdeg[0];
    assert(!sky_wing_init(&wing, &config) && wing.fault == SKY_WING_BAD_CONFIG);

    config = sky_wing_demo;
    config.servo_mdeg[2] = config.servo_mdeg[0] - 1;
    assert(!sky_wing_init(&wing, &config) && wing.fault == SKY_WING_BAD_CONFIG);

    config = sky_wing_demo;
    config.target_mdeg[SKY_WING_GLIDE] = config.wing_mdeg[2] + 1;
    assert(!sky_wing_init(&wing, &config) && wing.fault == SKY_WING_BAD_CONFIG);

    config = sky_wing_demo;
    config.rate_mdeg_s = 0;
    assert(!sky_wing_init(&wing, &config) && wing.fault == SKY_WING_BAD_CONFIG);
}

static int32_t command_delta(wing_fixture_t *t, sky_wing_intent_t intent, uint32_t elapsed_us)
{
    int32_t prior = t->wing.servo_cmd_mdeg;
    int32_t max_step = sky_wing_demo.rate_mdeg_s * (int32_t)SKY_WING_PERIOD_US / 1000000;

    new_sample(t, elapsed_us, prior);
    assert(step(t, intent));
    int32_t delta = t->wing.servo_cmd_mdeg - prior;
    assert(delta >= -max_step && delta <= max_step);
    return delta;
}

static void test_motion(void)
{
    wing_fixture_t t = fixture(&sky_wing_demo, 0);
    const int32_t max_accel_step = 50;

    assert(step(&t, SKY_WING_LAUNCH));
    assert(t.wing.servo_cmd_mdeg == 0 && !t.wing.ready);
    int32_t first = command_delta(&t, SKY_WING_LAUNCH, SKY_WING_PERIOD_US);
    assert(first > 0 && first <= max_accel_step);
    for (unsigned i = 0u; i < 8u; ++i)
        assert(command_delta(&t, SKY_WING_LAUNCH, SKY_WING_PERIOD_US) > 0);
    int32_t prior_delta = command_delta(&t, SKY_WING_LAUNCH, FEEDBACK_AGE_US);
    assert(prior_delta > first);
    assert(!t.wing.ready);

    for (unsigned i = 0u; i < 80u && !t.wing.ready; ++i) {
        int32_t delta = command_delta(&t, SKY_WING_GROUND, SKY_WING_PERIOD_US);
        assert(delta - prior_delta <= max_accel_step && prior_delta - delta <= max_accel_step);
        assert(t.wing.servo_cmd_mdeg >= -5000 && t.wing.servo_cmd_mdeg < 10000);
        prior_delta = delta;
    }
    assert(t.wing.ready && t.wing.servo_cmd_mdeg == -5000);
    (void)command_delta(&t, SKY_WING_RUNUP, SKY_WING_PERIOD_US);
    assert(!t.wing.ready);
}

static void test_settling(void)
{
    wing_fixture_t t = fixture(&sky_wing_demo, 0);
    const uint32_t settle_us = sky_wing_demo.settle_ms * 1000u;

    assert(step(&t, SKY_WING_NEUTRAL) && !t.wing.ready);
    tick(&t, SKY_WING_NEUTRAL, 0);
    for (uint32_t age = SKY_WING_PERIOD_US; age <= FEEDBACK_AGE_US; age += SKY_WING_PERIOD_US) {
        t.now_us += SKY_WING_PERIOD_US;
        assert(step(&t, SKY_WING_NEUTRAL) && !t.wing.ready);
    }
    tick(&t, SKY_WING_NEUTRAL, 0);
    for (uint32_t elapsed = 0u; elapsed <= settle_us; elapsed += SKY_WING_PERIOD_US)
        tick(&t, SKY_WING_NEUTRAL, 0);
    assert(t.wing.ready);

    /* Axis feedback converts exactly to 200 and 204 mdeg at these offsets. */
    tick(&t, SKY_WING_NEUTRAL, 250);
    assert(t.wing.ready);
    tick(&t, SKY_WING_NEUTRAL, 255);
    assert(!t.wing.ready);
    for (uint32_t elapsed = 0u; elapsed < settle_us; elapsed += SKY_WING_PERIOD_US) {
        tick(&t, SKY_WING_NEUTRAL, 0);
        assert(!t.wing.ready);
    }
    tick(&t, SKY_WING_NEUTRAL, 0);
    assert(t.wing.ready);
}

static void test_faults(void)
{
    wing_fixture_t t = fixture(&sky_wing_demo, 0);
    t.feedback.t_us -= FEEDBACK_AGE_US;
    assert(step(&t, SKY_WING_NEUTRAL));
    t.now_us += SKY_WING_PERIOD_US;
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_STALE);
    new_sample(&t, SKY_WING_PERIOD_US, 0);
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_STALE);
    assert(sky_wing_init(&t.wing, &sky_wing_demo));
    assert(step(&t, SKY_WING_NEUTRAL));

    t = fixture(&sky_wing_demo, 0);
    assert(step(&t, SKY_WING_NEUTRAL));
    new_sample(&t, SKY_WING_PERIOD_US, 0);
    t.feedback.seq = UINT32_MAX - 1u;
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_BAD_FEEDBACK);

    t = fixture(&sky_wing_demo, 0);
    assert(step(&t, SKY_WING_NEUTRAL));
    t.now_us += SKY_WING_PERIOD_US;
    t.feedback.t_us = t.now_us;
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_BAD_FEEDBACK);

    t = fixture(&sky_wing_demo, 0);
    t.feedback.valid = 0u;
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_BAD_FEEDBACK);

    t = fixture(&sky_wing_demo, sky_wing_demo.servo_mdeg[0] - 1);
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_LIMIT);
    t = fixture(&sky_wing_demo, sky_wing_demo.servo_mdeg[2] + 1);
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_LIMIT);

    t = fixture(&sky_wing_demo, 0);
    assert_fault(&t, (sky_wing_intent_t)(SKY_WING_GLIDE + 1), SKY_WING_BAD_INTENT);

    t = fixture(&sky_wing_demo, 0);
    assert(step(&t, SKY_WING_NEUTRAL));
    new_sample(&t, SKY_WING_PERIOD_US - 1u, 0);
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_TIMING);

    t = fixture(&sky_wing_demo, 0);
    assert(step(&t, SKY_WING_NEUTRAL));
    new_sample(&t, FEEDBACK_AGE_US + 1u, 0);
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_TIMING);
}

static void test_timeout(void)
{
    wing_fixture_t t = fixture(&sky_wing_demo, 0);
    const uint32_t timeout_us = sky_wing_demo.timeout_ms * 1000u;

    assert(step(&t, SKY_WING_LAUNCH));
    for (uint32_t elapsed = SKY_WING_PERIOD_US; elapsed <= timeout_us; elapsed += SKY_WING_PERIOD_US) {
        tick(&t, SKY_WING_LAUNCH, 0);
        assert(!t.wing.ready);
    }
    assert(t.wing.servo_cmd_mdeg == 10000 && t.wing.actual_mdeg == 0);
    new_sample(&t, SKY_WING_PERIOD_US, 0);
    assert_fault(&t, SKY_WING_LAUNCH, SKY_WING_TIMEOUT);
    new_sample(&t, SKY_WING_PERIOD_US, 0);
    assert_fault(&t, SKY_WING_NEUTRAL, SKY_WING_TIMEOUT);
}

void test_wing(void)
{
    test_calibration();
    test_invalid_calibration();
    test_motion();
    test_settling();
    test_faults();
    test_timeout();
}
