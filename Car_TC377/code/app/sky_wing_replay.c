#include "code/app/sky_wing_replay.h"
#include "code/app/sky_replay_line.h"
#include "code/bsp/sky_uart.h"
#include "code/services/sky_periodic.h"

static void stop(sky_wing_replay_t *r, sky_race_fault_t why)
{
    r->wing.enabled = r->wing.ready = 0u;
    sky_race_abort(&r->race, why);
}

void sky_wing_replay_init(sky_wing_replay_t *r, const uint8_t order[4],
                          const sky_wing_config_t *config, uint32_t now_us)
{
    memset(r, 0, sizeof(*r));
    sky_race_replay_init(&r->race, order, now_us);
    if (r->race.terrain.sim.failed) { return; }
    if (!sky_wing_init(&r->wing, config)) { stop(r, SKY_RACE_WING); return; }
    r->shaft_mdeg = config->servo_mdeg[1];
}

/* 轴角真值只跟随上一拍的限速指令。模拟一阶滞后，另限轴速，反馈不读取档位目标。 */
static void servo_model(sky_wing_replay_t *r, uint32_t now)
{
    if (r->wing.enabled && !r->stalled) {
        int32_t delta = r->wing.servo_cmd_mdeg - r->shaft_mdeg;
        int32_t step = (delta + (delta < 0 ? -2 : 2)) / 3;
        int32_t limit = r->wing.config.rate_mdeg_s / 200;
        if (step > limit) { step = limit; }
        if (step < -limit) { step = -limit; }
        r->shaft_mdeg += step;
    }
    if (!r->dropout) {
        r->feedback = (sky_wing_feedback_t){ .seq = r->feedback.seq + 1u, .t_us = now,
            .servo_mdeg = r->shaft_mdeg, .valid = 1u };
    }
}

static void step(sky_wing_replay_t *r)
{
    sky_race_replay_t *race = &r->race;
    sky_track_replay_t *s = &race->terrain.sim;
    uint32_t now = s->sample_us + SKY_WING_PERIOD_US;
    ++r->ticks;
    servo_model(r, now);
    /* 预热期间先就位。随后本拍反馈仅确认上一拍的档位，新档从下一拍起执行。 */
    sky_wing_intent_t intent = s->index < 400u ? SKY_WING_GROUND : race->requested;
    if (!sky_wing_step(&r->wing, intent, &r->feedback, now)) {
        stop(r, SKY_RACE_WING);
        return;
    }
    if (s->course.phase == SKY_C_FINISHED) {
        /* 冲线即撤销牵引，车模停止推进，仅等待翼面平滑回中。 */
        s->sample_us = now;
        s->done = r->wing.ready;
        return;
    }
    uint8_t ready = r->wing.ready && r->wing.intent == race->requested;
    sky_race_fault_t why = sky_race_step(race, ready);
    if (why != SKY_RACE_OK) { stop(r, why); return; }
    if (s->course.phase == SKY_C_FINISHED) { s->done = 0u; }
    /* 触地稳定才允许切地面档，地面档确认后才恢复牵引。 */
    if (race->requested == SKY_WING_GROUND && (!r->wing.ready || intent != SKY_WING_GROUND)) {
        race->dispatch.out.drive = 0u;
        race->dispatch.out.target_mm_s = 0;
    }
}

static void field(sky_track_replay_t *s, const char *name, int32_t value)
{
    sky_replay_field(s->line, sizeof(s->line), &s->remaining, name, value);
}

static void report(sky_wing_replay_t *r)
{
    sky_track_replay_t *s = &r->race.terrain.sim;
    if (s->remaining) { ++s->dropped; return; }
    if (s->done) {
        s->pending = s->failed ? "WING V0.21 REPLAY FAIL\r\n" : "WING V0.21 REPLAY FINISH\r\n";
        s->remaining = (uint16_t)strlen(s->pending);
        return;
    }
    field(s, "WING ms=", (int32_t)r->ticks * 5);
    field(s, " leg=", s->course.leg);
    field(s, " phase=", s->course.phase);
    field(s, " gear=", r->wing.intent);
    field(s, " cmd=", r->wing.cmd_mdeg);
    field(s, " actual=", r->wing.actual_mdeg);
    field(s, " ready=", r->wing.ready);
    field(s, " drive=", r->race.dispatch.out.drive);
    s->line[s->remaining++] = '\r';
    s->line[s->remaining++] = '\n';
    s->pending = s->line;
}

void sky_wing_replay_poll(sky_wing_replay_t *r, uint32_t now_us)
{
    sky_track_replay_t *s = &r->race.terrain.sim;
    if (sky_periodic_take(&s->base_us, now_us, s->done ? 1000000u : SKY_WING_PERIOD_US)) {
        sky_wing_intent_t old = r->wing.intent;
        uint8_t ready = r->wing.ready;
        if (!s->done) { step(r); }
        if (s->uart_ready && (s->done || r->ticks % 200u == 0u ||
            old != r->wing.intent || ready != r->wing.ready)) { report(r); }
    }
    if (s->remaining) {
        uint16_t n = sky_uart_try_write(s->pending, s->remaining);
        s->pending += n;
        s->remaining -= n;
    }
}
