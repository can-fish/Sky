/* Feed the actual V0.13 motor adapter to the TC264 bench receiver.
 * Quantize as in sky_pwm.c, then simulate 100 MHz TIM captures. */
#include "sky_test.h"
#include "code/actuator/sky_bldc.h"
#include "code/bsp/sky_pwm.h"
#include "bldc_pwm_guard.h"

static uint16_t wire_pm;

uint8_t sky_pwm_init(void)
{
    wire_pm = 0u;
    return 1u;
}

void sky_pwm_set_duty_pm(uint16_t duty_pm)
{
    wire_pm = duty_pm;
}

static void run_pair(uint32_t tom_period, uint32_t offset)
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

    for (uint32_t ms = 0; ms < 160; ++ms) {
        uint8_t run = ms < 60 || ms >= 90;
        uint32_t us = ms * 1000u;
        if (ms % 10 == 0) {
            /* First start mirrors the 2 per mille / 10 ms initial ramp.
             * Second start exercises the adapter's own slew limit. */
            gate.cmd.t_publish_us = us;
            gate.cmd.drive_mode = run ? SKY_DRIVE_ENABLED : SKY_DRIVE_DISABLED;
            gate.cmd.drive_value = !run ? 0 : ms < 60 ? 2 * (int)(ms / 10 + 1) : 80;
        }
        if (ms == 140) { gate.fault = SKY_FAULT_FB_LOST; }
        sky_bldc_step(&tx, us, &gate);
        now += 100000u;
        if (wire_pm) {
            uint32_t ticks = tom_period * wire_pm / 1000u;
            pwm_guard_capture(&rx, now, 100000u, ticks * 100000u / tom_period, 1);
        }
        uint16_t out = pwm_guard_service(&rx, now + offset, 1, 0, 0);
        CHECK(out <= 400u, "TC264 bench ceiling");
        if ((ms >= 20 && ms < 60) || (ms >= 110 && ms < 140)) {
            CHECK(rx.phase == PWM_ACTIVE && out > 10u, "new ramp authorizes drive");
        }
        if (ms >= 60 && ms < 90) {
            CHECK(out <= 10u && !rx.fault, "stop tail stays in TC264 brake range");
            if (ms >= 73) { CHECK(rx.phase == PWM_READY && out == 0, "normal stop"); }
        }
        if (ms >= 140) { CHECK(wire_pm == 0, "TC377 fault skips stop tail"); }
        if (ms >= 143) {
            CHECK(rx.fault == PWM_FAULT_TIMEOUT && out == 0, "lost PWM latches");
        }
    }
}

int pwm_pair_test(void)
{
    printf("== TC377 V0.13 ramp/stop and TC264 PWM reception ==\n");
    run_pair(6250u, 0u);
    run_pair(12500u, 99000u);
    return sky_test_result();
}
