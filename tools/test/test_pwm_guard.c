#include "bldc_pwm_guard.h"
#include "bldc_pot.h"
#include "bldc_stop.h"
#include "bldc_monitor.h"
#include "sky_test.h"

extern int pwm_pair_test(void);

enum { TICKS_PER_MS = 100000u, FRAME = 92000u };

typedef struct {
    pwm_guard_t guard;
    uint32_t now;
} fixture_t;

static fixture_t fixture(uint32_t now)
{
    fixture_t f;
    f.now = now;
    pwm_guard_init(&f.guard, TICKS_PER_MS, now);
    return f;
}

static uint16_t pin(fixture_t *f, uint8_t enabled, uint8_t high, uint8_t inhibit)
{
    f->now += TICKS_PER_MS;
    return pwm_guard_service(&f->guard, f->now, enabled, high, inhibit);
}

static uint16_t frame(fixture_t *f, uint32_t period, uint32_t high, uint8_t coherent)
{
    f->now += TICKS_PER_MS;
    pwm_guard_capture(&f->guard, f->now, period, high, coherent);
    return pwm_guard_service(&f->guard, f->now, 1u, 0u, 0u);
}

static void quiet(fixture_t *f, unsigned samples)
{
    for (unsigned i = 0u; i < samples; ++i) {
        CHECK(pin(f, 0u, 0u, 0u) == 0u, "disabled input cannot release duty");
    }
}

static void arm(fixture_t *f)
{
    quiet(f, 20u);
    CHECK(f->guard.phase == PWM_LOCKED, "idle samples alone do not arm");
    CHECK(pin(f, 1u, 0u, 0u) == 0u && f->guard.phase == PWM_READY &&
          f->guard.fault == PWM_FAULT_NONE && f->guard.fault_time == 0u,
          "20 idle samples and explicit EN clear the fault and enter ready");
}

static void sync_neutral(fixture_t *f)
{
    uint32_t accepted = f->guard.accepted;
    CHECK(frame(f, FRAME * 30u, 0u, 0u) == 0u && f->guard.phase == PWM_SYNC &&
          f->guard.accepted == accepted, "discard first capture after idle");
    CHECK(frame(f, FRAME, 96u, 1u) == 0u, "first 1 per mille frame stays off");
    CHECK(frame(f, FRAME, 96u, 1u) == 0u, "second 1 per mille frame stays off");
}

static void start(fixture_t *f)
{
    sync_neutral(f);
    CHECK(frame(f, 108000u, 210u, 1u) == 9u && f->guard.phase == PWM_ACTIVE,
          "quantized 2 per mille starts after two neutral frames");
}

static fixture_t running(void)
{
    fixture_t f = fixture(0u);
    arm(&f);
    start(&f);
    return f;
}

static void locked(const fixture_t *f, pwm_fault_t fault, uint32_t when)
{
    CHECK(f->guard.phase == PWM_LOCKED && f->guard.request == 0u, "lock clears duty");
    CHECKV(f->guard.fault == fault, "fault records the first cause", f->guard.fault);
    CHECKV(f->guard.fault_time == when, "fault records the first timestamp", f->guard.fault_time);
}

static void test_arm_and_reauthorize(void)
{
    fixture_t f = fixture(0u);
    CHECK(pin(&f, 1u, 0u, 0u) == 0u && f.guard.phase == PWM_LOCKED,
          "already enabled at power-up cannot arm");
    quiet(&f, 19u);
    CHECK(pin(&f, 1u, 0u, 0u) == 0u && f.guard.phase == PWM_LOCKED,
          "19 quiet samples cannot arm");
    quiet(&f, 19u);
    CHECK(pin(&f, 0u, 1u, 0u) == 0u, "high pin resets disabled quiet interval");
    quiet(&f, 19u);
    pwm_guard_capture(&f.guard, f.now, FRAME, 96u, 1u);
    quiet(&f, 1u);
    CHECK(pin(&f, 1u, 0u, 0u) == 0u && f.guard.phase == PWM_LOCKED,
          "capture resets disabled quiet interval");

    arm(&f);
    start(&f);
    CHECK(pin(&f, 1u, 0u, 1u) == 0u, "inhibit removes active duty immediately");
    uint32_t fault_time = f.now;
    locked(&f, PWM_FAULT_INHIBIT, fault_time);
    for (unsigned i = 0u; i < 21u; ++i) {
        CHECK(pin(&f, 1u, 0u, 0u) == 0u, "cleared inhibit with EN still enabled stays locked");
    }
    locked(&f, PWM_FAULT_INHIBIT, fault_time);
    arm(&f);
    start(&f);
    CHECK(pin(&f, 0u, 0u, 0u) == 0u, "disabling the board removes active duty immediately");
    locked(&f, PWM_FAULT_ENABLE, f.now);
}

static void test_start_and_normal_stop(void)
{
    fixture_t f = running();
    CHECK(frame(&f, FRAME, 3680u, 1u) == 200u, "running frame updates applied duty");
    for (unsigned i = 0u; i < 10u; ++i) {
        CHECK(frame(&f, FRAME, 88u, 1u) == 4u, "10 ms stop ramp applies neutral duty");
    }
    CHECK(pin(&f, 1u, 0u, 0u) == 4u, "one missing frame below timeout holds duty");
    CHECK(pin(&f, 1u, 0u, 0u) == 4u, "two missing frames below timeout hold duty");
    CHECK(pin(&f, 1u, 0u, 0u) == 0u && f.guard.phase == PWM_READY &&
          f.guard.fault == PWM_FAULT_NONE, "neutral train then DC low stops without a fault");
    start(&f);

    f = fixture(0u);
    arm(&f);
    CHECK(frame(&f, FRAME, 96u, 1u) == 0u, "first frame only synchronizes");
    CHECK(frame(&f, FRAME, 96u, 1u) == 0u, "one validated neutral frame stays off");
    CHECK(frame(&f, FRAME, 196u, 1u) == 0u, "premature start stays off");
    locked(&f, PWM_FAULT_START, f.now);

    const uint32_t invalid_start[] = { 156u, 212u };
    for (unsigned i = 0u; i < sizeof(invalid_start) / sizeof(invalid_start[0]); ++i) {
        f = fixture(0u);
        arm(&f);
        sync_neutral(&f);
        CHECK(frame(&f, FRAME, invalid_start[i], 1u) == 0u, "start outside 1.7..2.3 per mille stays off");
        locked(&f, PWM_FAULT_START, f.now);
    }
}

static void test_capture_limits(void)
{
    fixture_t f = running();
    CHECK(frame(&f, 90000u, 180u, 1u) == 10u, "inclusive minimum period");
    CHECK(frame(&f, 110000u, 220u, 1u) == 10u, "inclusive maximum period");
    CHECK(frame(&f, 90000u, 63u, 1u) == 3u, "inclusive minimum duty");
    CHECK(frame(&f, FRAME, 13824u, 1u) == 751u, "above previous 15 percent wire limit");
    CHECK(frame(&f, FRAME, 36823u, 1u) == 2000u, "inclusive maximum wire duty clamps to 400 per mille");

    const struct {
        uint32_t period;
        uint32_t high;
        uint8_t coherent;
        pwm_fault_t fault;
    } invalid[] = {
        { 100000u,          200u, 1u, PWM_FAULT_PERIOD },
        {       0u,            0u, 1u, PWM_FAULT_PERIOD },
        {  89999u,          190u, 1u, PWM_FAULT_PERIOD },
        { 110001u,          210u, 1u, PWM_FAULT_PERIOD },
        {   FRAME,            0u, 1u, PWM_FAULT_WIDTH },
        {   FRAME,           64u, 1u, PWM_FAULT_WIDTH },
        {   FRAME,        36824u, 1u, PWM_FAULT_WIDTH },
        {   FRAME,         FRAME, 1u, PWM_FAULT_WIDTH },
        {   FRAME,    UINT32_MAX, 1u, PWM_FAULT_WIDTH },
        {   FRAME,          200u, 0u, PWM_FAULT_CAPTURE }
    };
    for (unsigned i = 0u; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        f = running();
        uint32_t accepted = f.guard.accepted;
        CHECK(frame(&f, invalid[i].period, invalid[i].high, invalid[i].coherent) == 0u,
              "invalid capture removes duty");
        CHECK(f.guard.accepted == accepted, "invalid capture does not count as accepted");
        locked(&f, invalid[i].fault, f.now);
    }
}

static void test_signal_loss_and_reconnect(void)
{
    fixture_t f = running();
    CHECK(pin(&f, 1u, 0u, 0u) == 9u, "one missing frame holds duty");
    CHECK(pin(&f, 1u, 0u, 0u) == 9u, "two missing frames hold duty");
    CHECK(pin(&f, 1u, 0u, 0u) == 0u, "missing edges time out at 3 ms");
    uint32_t fault_time = f.now;
    locked(&f, PWM_FAULT_TIMEOUT, fault_time);
    for (unsigned i = 0u; i < 4u; ++i) {
        CHECK(frame(&f, FRAME, 3680u, 1u) == 0u, "live PWM reconnect cannot restart");
    }
    CHECK(pin(&f, 0u, 0u, 1u) == 0u, "later inhibit still holds duty off");
    locked(&f, PWM_FAULT_TIMEOUT, fault_time);
    arm(&f);
    CHECK(frame(&f, FRAME, 3680u, 1u) == 0u, "first reconnect edge only synchronizes");
    CHECK(frame(&f, FRAME, 3680u, 1u) == 0u, "running PWM cannot bypass startup after rearm");
    locked(&f, PWM_FAULT_START, f.now);

    f = running();
    (void)pin(&f, 1u, 0u, 0u);
    (void)pin(&f, 1u, 0u, 0u);
    CHECK(frame(&f, FRAME, 200u, 1u) == 0u, "capture at timeout cannot mask missing edges");
    locked(&f, PWM_FAULT_TIMEOUT, f.now);
}

static void test_high_and_service_gap(void)
{
    fixture_t f = fixture(0u);
    arm(&f);
    (void)pin(&f, 1u, 1u, 0u);
    (void)pin(&f, 1u, 1u, 0u);
    (void)pin(&f, 1u, 0u, 0u);
    (void)pin(&f, 1u, 1u, 0u);
    (void)pin(&f, 1u, 1u, 0u);
    CHECK(f.guard.phase == PWM_READY, "ready tolerates two consecutive high samples");
    CHECK(pin(&f, 1u, 1u, 0u) == 0u, "third high sample locks ready input");
    locked(&f, PWM_FAULT_HIGH, f.now);

    f = running();
    for (unsigned i = 0u; i < 5u; ++i) {
        (void)frame(&f, FRAME, 96u, 1u);
    }
    (void)pin(&f, 1u, 1u, 0u);
    (void)pin(&f, 1u, 1u, 0u);
    CHECK(pin(&f, 1u, 1u, 0u) == 0u, "stuck high locks even after a neutral train");
    locked(&f, PWM_FAULT_HIGH, f.now);

    f = running();
    f.now += 3u * TICKS_PER_MS - 1u;
    CHECK(pwm_guard_service(&f.guard, f.now, 1u, 0u, 0u) == 9u,
          "service gap one tick below timeout retains duty");
    f.now += 3u * TICKS_PER_MS;
    CHECK(pwm_guard_service(&f.guard, f.now, 1u, 0u, 0u) == 0u,
          "service gap at timeout removes duty");
    locked(&f, PWM_FAULT_SERVICE, f.now);
}

static void test_heartbeat(void)
{
    fixture_t f = fixture(UINT32_MAX - 35u * TICKS_PER_MS);
    arm(&f);
    sync_neutral(&f);
    CHECK(!frame(&f, FRAME, 184u, 1u), "startup waits for actual carrier change");
    CHECK(!frame(&f, FRAME, 3680u, 1u), "duty cannot authorize a fixed carrier");
    CHECK(frame(&f, 108000u, 4320u, 1u) == 200u, "new carrier authorizes");
    for (unsigned i = 1; i < 25; ++i) {
        CHECK(frame(&f, 108000u, 4320u + i, 1u) >= 200u, "duty change never renews heartbeat");
    }
    CHECK(!frame(&f, FRAME, 3680u, 1u), "late change at deadline cannot renew lease");
    locked(&f, PWM_FAULT_HEARTBEAT, f.now);
    CHECK(!frame(&f, 108000u, 4320u, 1u), "resumed heartbeat cannot rearm");
    arm(&f);
    start(&f);
    for (unsigned i = 0; i < 25; ++i) {
        CHECK(frame(&f, FRAME, 3680u, 1u) == 200u, "valid short before deadline");
    }
    CHECK(!pin(&f, 1u, 0u, 0u), "service detects heartbeat loss without waiting for next edge");
    locked(&f, PWM_FAULT_HEARTBEAT, f.now);
}

static void test_clock(void)
{
    fixture_t f;
    const uint32_t invalid_clock[] = { 0u, UINT32_MAX / 3u + 1u };
    for (unsigned i = 0u; i < sizeof(invalid_clock) / sizeof(invalid_clock[0]); ++i) {
        f.now = 123u;
        pwm_guard_init(&f.guard, invalid_clock[i], f.now);
        locked(&f, PWM_FAULT_CLOCK, f.now);
        quiet(&f, 20u);
        CHECK(pin(&f, 1u, 0u, 0u) == 0u, "invalid clock cannot be rearmed");
        locked(&f, PWM_FAULT_CLOCK, 123u);
    }

    f = running();
    CHECK(pwm_guard_service(&f.guard, f.now, 1u, 0u, 0u) == 0u, "stalled STM");
    locked(&f, PWM_FAULT_CLOCK, f.now);
    quiet(&f, 20u);
    CHECK(pin(&f, 1u, 0u, 0u) == 0u && f.guard.phase == PWM_LOCKED,
          "stalled STM requires reinitialization");

    f = fixture(UINT32_MAX - 24u * TICKS_PER_MS);
    arm(&f);
    start(&f);
    CHECK(f.now < TICKS_PER_MS, "startup captures and service cross the low STM rollover");

    f = fixture(UINT32_MAX - 26u * TICKS_PER_MS);
    arm(&f);
    start(&f);
    CHECK(pin(&f, 1u, 0u, 0u) == 9u, "rollover vicinity holds fresh duty");
    CHECK(pin(&f, 1u, 0u, 0u) == 9u && f.now < TICKS_PER_MS,
          "edge timeout tracks elapsed ticks across rollover");
    CHECK(pin(&f, 1u, 0u, 0u) == 0u, "edge timeout fires at 3 ms across rollover");
    locked(&f, PWM_FAULT_TIMEOUT, f.now);
}

static void test_adc_mode(void)
{
    bldc_pot_t p={0};
    for (int i=0;i<120;i++) {
        CHECK(!bldc_pot_step(&p,1,0,0,0,.6f),"high pot cannot arm");
    }
    CHECK(!bldc_pot_step(&p,1,1,0,0,0) && !p.armed,"no hot enable");
    for (int i=0;i<100;i++) {
        CHECK(!bldc_pot_step(&p,1,0,0,0,0),"wait for low pot");
    }
    CHECK(p.code==DD_ADC_WAIT,"ready for physical EN");
    CHECK(!bldc_pot_step(&p,1,1,0,0,0) && p.armed,"arm only at zero");
    for (unsigned i=1;i<500;i++) {
        CHECK(bldc_pot_step(&p,1,1,0,0,1.0f)==(i>400 ? 400 : i),"slew and ceiling");
    }
    CHECK(!bldc_pot_step(&p,1,1,0,0,.04f),"zero stops immediately");
    for(int i=0;i<4;i++) {
        p=(bldc_pot_t){.armed=1,.duty=200};
        CHECK(!bldc_pot_step(&p,i!=0,i!=1,i==2,i==3,.8f) && !p.armed,"immediate inhibit");
        CHECK(!bldc_pot_step(&p,1,1,0,0,.8f),"cannot restart without rearm");
    }
    CHECK((int)DD_HEARTBEAT==(int)PWM_FAULT_HEARTBEAT,"diagnostic numbering");
}

static void test_motor_monitor(void)
{
    bldc_phase_peaks_t p = {0};
    bldc_phase_observe(&p, -6.0f, 3.0f, 2.0f);
    bldc_phase_observe(&p, 1.0f, -4.0f, -2.0f);
    CHECK(p.a == 6.0f && p.b == 4.0f && p.c == 2.0f, "independent absolute peaks");
    float room = bldc_ntc_celsius(2048u);
    CHECK(room > 24.9f && room < 25.1f && !bldc_ntc_trip(2048u, room, 60.0f), "10k NTC at room temperature");
    CHECK(bldc_ntc_trip(800u, bldc_ntc_celsius(800u), 60.0f) &&
          bldc_ntc_trip(816u, 60.0f, 60.0f), "hot and exact temperature limit");
    CHECK(bldc_ntc_trip(0u, 25.0f, 60.0f) && bldc_ntc_trip(4095u, 25.0f, 60.0f) &&
          !bldc_ntc_valid(16u) && !bldc_ntc_valid(4079u), "open and short cannot masquerade as ambient");
    CHECK(bldc_stop_mode(BLDC_BRAKE, 9, 1, 1200) == BLDC_BRAKE, "startup handshake stays parked");
    CHECK(bldc_stop_mode(BLDC_DRIVE, 5, 1, 3000) == BLDC_BRAKE, "manual neutral brakes immediately");
    CHECK(bldc_stop_mode(BLDC_DRIVE, 9, 1, -501) == BLDC_COAST &&
          bldc_stop_mode(BLDC_COAST, 0, 1, 501) == BLDC_COAST, "coast in both directions");
    CHECK(bldc_stop_mode(BLDC_COAST, 0, 1, 500) == BLDC_BRAKE &&
          bldc_stop_mode(BLDC_COAST, 0, 0, 3000) == BLDC_BRAKE, "low RPM or fault ends coast");
}

int main(void)
{
    test_motor_monitor();
    test_adc_mode();
    CHECK(pwm_pair_test() == 0, "paired TC377/TC264");
    printf("== TC264 PWM validation, timeout and re-authorization ==\n");
    test_arm_and_reauthorize();
    test_start_and_normal_stop();
    test_capture_limits();
    test_signal_loss_and_reconnect();
    test_high_and_service_gap();
    test_heartbeat();
    test_clock();
    return sky_test_result();
}
