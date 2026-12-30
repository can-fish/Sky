/* Feed the actual motor adapter to the TC264 bench receiver.
 * Quantize as in sky_pwm.c, then simulate 100 MHz TIM captures. */
#include "sky_test.h"
#include "code/actuator/sky_bldc.h"
#include "code/bsp/sky_pwm.h"
#include "bldc_pwm_guard.h"
#include "bldc_stop.h"

static uint16_t wire_pm;
static uint8_t wire_phase;

uint8_t sky_pwm_init(void)
{
    wire_pm = 0u;
    return 1u;
}

void sky_pwm_set_duty_pm(uint16_t duty_pm, uint8_t phase)
{
    wire_pm = duty_pm;
    wire_phase = phase;
}

static void run_pair(uint32_t tom_period, uint32_t offset, uint8_t freeze)
{
    pwm_guard_t rx;
    sky_bldc_t tx;
    sky_gate_t gate = {0};
    uint32_t now = 0u;
    sky_bldc_init(&tx);
    pwm_guard_init(&rx, 100000u, now);
    for (unsigned ms = 0; ms < 20; ++ms) {
        now += 100000u;
        CHECK(!pwm_guard_service(&rx, now, 0, 0, 0), "EN off");
    }
    now += 100000u;
    CHECK(!pwm_guard_service(&rx, now, 1, 0, 0) && rx.phase == PWM_READY, "arm at idle");

    uint32_t next = now + offset, period = 100000u, high = 0u;
    uint8_t bridge = BLDC_BRAKE;
    const uint32_t stop = freeze ? 140u : 2200u;
    for (uint32_t ms = 0; ms < stop + 40u; ++ms) {
        uint8_t run = ms < 60 || ms >= 90;
        uint32_t us = ms * 1000u;
        if (ms % 10 == 0 && (!freeze || ms < 140)) {
            /* First start mirrors the 2 per mille / 10 ms initial ramp.
             * Second start exercises the adapter's own slew limit. */
            gate.cmd.t_publish_us = us;
            ++gate.cmd.seq;
            gate.cmd.drive_mode = run ? SKY_DRIVE_ENABLED : SKY_DRIVE_DISABLED;
            gate.cmd.drive_value = !run ? 0 : ms < 60 ? 2 * (int)(ms / 10 + 1) : freeze ? 6 : 400;
            if (!freeze && ms == 50u) { gate.cmd.drive_value = SKY_DRIVE_RELEASE_PM; }
        }
        if (ms == stop && !freeze) { gate.fault = SKY_FAULT_FB_LOST; }
        if (!freeze || ms < 140) { sky_bldc_step(&tx, us, &gate); }
        now += 100000u;
        /* TIM captures the previous cycle at the next rising edge.
           A stalled TC377 leaves the TOM shadow pair unchanged. */
        while (next < now) {
            if (wire_pm) { pwm_guard_capture(&rx, next, period, high, 1); }
            uint32_t counts = sky_pwm_ticks(tom_period, wire_phase);
            period = counts * 100000u / tom_period;
            high = (counts * wire_pm / 1000u) * 100000u / tom_period;
            next += period;
        }
        uint16_t out = pwm_guard_service(&rx, now, 1, 0, 0);
        bridge = bldc_stop_mode(bridge, out, rx.phase == PWM_ACTIVE || rx.phase == PWM_READY,
                                ms < 82u ? -2000 : -450);
        if (!freeze && ms >= 53u && ms < 82u) { CHECK(bridge == BLDC_COAST, "release through tail and READY"); }
        if (freeze && ms >= 63u && ms < 82u) { CHECK(bridge == BLDC_BRAKE, "direct stop bypasses coast"); }
        if (ms >= 82u && ms < 90u) { CHECK(bridge == BLDC_BRAKE, "low speed ends coast"); }
        CHECK(out <= 2000u, "TC264 bench ceiling");
        if (!freeze && ms >= 2100u && ms < stop) {
            CHECK(wire_pm == 400u && out >= 1998u && !rx.fault, "40 percent reaches TC264");
        }
        if ((ms >= 20 && ms < (freeze ? 60u : 50u)) || (ms >= 110 && ms < 140)) {
            CHECK(rx.phase == PWM_ACTIVE && out > 10u, "new ramp authorizes drive");
        }
        if (ms >= 62 && ms < 90) {
            CHECK(out <= 10u && !rx.fault, "stop tail stays in TC264 brake range");
            if (ms >= 73) { CHECK(rx.phase == PWM_READY && out == 0, "normal stop"); }
        }
        if (freeze && ms >= 140) {
            CHECK(wire_pm == 6, "frozen hardware keeps its last duty");
            if (ms >= 158) {
                CHECK(!out && rx.fault == PWM_FAULT_HEARTBEAT, "frozen carrier locks without signal loss");
            }
        } else if (ms >= stop + 3u) {
            CHECK(wire_pm == 0, "TC377 fault skips stop tail");
            CHECK(rx.fault == PWM_FAULT_TIMEOUT && out == 0, "lost PWM latches");
        }
    }
}

int pwm_pair_test(void)
{
    printf("== TC377 ramp/stop/freeze and TC264 PWM reception ==\n");
    for (uint32_t offset = 0; offset < 100000u; offset += 11000u) {
        run_pair(6250u, offset, 0);
        run_pair(12500u, offset, 0);
        run_pair(12500u, offset, 1);
    }
    return sky_test_result();
}
