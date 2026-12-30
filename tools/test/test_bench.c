#include "sky_test.h"
#include "bldc_speed_feedback.h"
#include "../../Common/protocol/sky_driver_diag.h"
#include "IfxPort.h"
#include "imu660ra_mock.h"
#include "tau1201_mock.h"
#include "code/app/sky_workers.h"
#include "code/common/sky_shared.h"
#include "code/bsp/sky_dl1b.h"
#include "code/bsp/sky_key.h"
#include "code/mission/sky_waypoint_config.h"
#include "code/bsp/sky_pwm.h"
#include "code/bsp/sky_servo_pwm.h"
#include "code/bsp/sky_speed_capture.h"
#include "code/bsp/sky_uart.h"
#include "code/services/sky_log.h"
#include "code/services/sky_time.h"
#include <math.h>
#include <string.h>

/* 只替换板级 I/O 和时间源。按键、调度、执行器均使用 TC377 的实现。 */
static sky_bench_t bench;
static sky_worker_t worker;
static uint32_t now_us, samples, writes;
static uint8_t s2, pwm_ok;
static uint16_t pwm_pm;
static uint8_t steering_keys, servo_ok = 1u;
static uint16_t steer_us;
static uint32_t steer_writes;
static uint8_t uart_ok = 1u, clock_ok = 1u;
static uint16_t uart_room = 12u;
static char uart_text[131072];
static unsigned uart_len, uart_calls;
static unsigned max_line, max_nav;
static uint32_t capture_clock = 100000000u;
static sky_speed_capture_t next_capture;
static uint8_t s5;
#if SKY_Z129_MODE != SKY_Z129_OFF
static uint8_t encoder_ok = 1u;
static uint16_t encoder_raw;
static sky_z129_result_t encoder_result;
#if SKY_Z129_MODE == SKY_Z129_SPI
static uint8_t encoder_reg, sent_reg, pending, send_ok;
static uint16_t rx_word;
#endif
#endif

#if SKY_SPEED_EXPECT_REVERSE
#define RUN_DIR "REV"
#else
#define RUN_DIR "FWD"
#endif

#if SKY_Z129_MODE != SKY_Z129_OFF
uint8_t sky_z129_port_init(void)
{
    encoder_raw = 0u;
    encoder_result = SKY_Z129_DATA;
#if SKY_Z129_MODE == SKY_Z129_SPI
    encoder_reg = SKY_Z129_REG6_EXPECTED;
    pending = sent_reg = 0u;
    send_ok = 1u;
#endif
    return encoder_ok;
}

#if SKY_Z129_MODE == SKY_Z129_SPI
uint8_t sky_z129_port_send(uint16_t command)
{
    CHECK(!pending && (command == 0u || command == 0x4600u), "one read-only encoder transfer at a time");
    if (!send_ok)
    {
        return 0u;
    }
    pending = 1u;
    rx_word = (uint16_t)(sent_reg ? (uint32_t)encoder_reg << 8 : (uint32_t)encoder_raw << 4);
    sent_reg = command == 0x4600u;
    return 1u;
}
#endif

sky_z129_result_t sky_z129_port_read(uint16_t *word)
{
#if SKY_Z129_MODE == SKY_Z129_SPI
    CHECK(pending, "no encoder read before command");
    pending = encoder_result == SKY_Z129_NONE;
    *word = rx_word;
#else
    *word = encoder_raw;
#endif
    return encoder_result;
}
#endif

uint32_t sky_speed_capture_init(void)
{
    next_capture = (sky_speed_capture_t){ .status = SKY_CAPTURE_NONE };
    return capture_clock;
}

sky_speed_capture_t sky_speed_capture_read(void)
{
    sky_speed_capture_t result = next_capture;
    next_capture.status = SKY_CAPTURE_NONE;
    return result;
}

int sky_uart_read(uint8_t data[16]) { (void)data; return 0; }
uint8_t sky_model_load(uint8_t p[8]) { (void)p; return 0; }
uint8_t sky_model_save(const uint8_t p[8]) { (void)p; return 1; }
static uint32_t stored_timed;
static unsigned timed_writes, timed_fail;
uint8_t sky_timed_save(uint32_t p)
{
    if (timed_fail) { return 0; }
    ++timed_writes;
    stored_timed = p;
    return 1;
}
uint8_t sky_timed_load(uint32_t *p) { *p = stored_timed; return stored_timed != 0u; }
uint8_t sky_vision_load(uint8_t data[4]) { (void)data; return 0; }
uint8_t sky_vision_save(const uint8_t data[4]) { (void)data; return 1; }
uint8_t sky_uart_init(void)
{
    uart_len = uart_calls = 0u;
    uart_text[0] = '\0';
    return uart_ok;
}

uint16_t sky_uart_try_write(const char *data, uint16_t length)
{
    ++uart_calls;
    uint16_t n = length < uart_room ? length : uart_room;
    if (uart_len + n >= sizeof(uart_text))
    {
        return 0u;
    }
    /* 每条记录首个片段的长度即整条记录长度，按首字母区分主记录与 NAV 记录。 */
    if (!uart_len || uart_text[uart_len - 1u] == '\n')
    {
        if (*data == 'N')
        {
            if (length > max_nav) { max_nav = length; }
        }
        else if (length > max_line)
        {
            max_line = length;
        }
    }
    memcpy(uart_text + uart_len, data, n);
    uart_len += n;
    uart_text[uart_len] = '\0';
    return n;
}

uint32_t sky_time_us(void) { return now_us; }
uint8_t sky_time_ready(void) { return clock_ok; }

/* 独立按实板引脚施加电平，连同 BSP 按键映射一起验证。 */
Ifx_P MODULE_P20 = {20u}, MODULE_P11 = {11u};
static uint8_t configured;

static uint8_t pin_bit(Ifx_P *port, uint8_t pin)
{
    if (port == &MODULE_P20 && pin == 6u) { return 1u; }
    if (port == &MODULE_P20 && pin == 7u) { return 2u; }
    if (port == &MODULE_P11 && pin == 2u) { return 4u; }
    if (port == &MODULE_P11 && pin == 3u) { return 8u; }
    CHECK(0, "unknown button pin");
    return 0u;
}

void IfxPort_setPinModeInput(Ifx_P *port, uint8_t pin, IfxPort_InputMode mode)
{
    CHECK(mode == IfxPort_InputMode_pullUp, "use internal pull-up");
    configured |= pin_bit(port, pin);
}

uint8_t IfxPort_getPinState(Ifx_P *port, uint8_t pin)
{
    uint8_t bit = pin_bit(port, pin);
    uint8_t down = (uint8_t)((s2 ? 1u : 0u) | steering_keys | (s5 ? 8u : 0u));
    if (bit == 1u) { ++samples; }
    return (down & bit) == 0u;
}

uint8_t sky_pwm_init(void)
{
    writes = 0u;
    pwm_pm = 0u;
    return pwm_ok;
}

void sky_pwm_set_duty_pm(uint16_t duty_pm, uint8_t phase)
{
    CHECK(pwm_ok && duty_pm <= 400u, "PWM must be initialized and capped at 40%");
    CHECK(phase <= 1u, "PWM heartbeat phase");
    if (pwm_pm != duty_pm) { ++writes; }
    pwm_pm = duty_pm;
}

uint8_t sky_servo_pwm_init(uint32_t frequency_hz, uint16_t center_us)
{
    CHECK(pwm_ok && frequency_hz == SKY_SERVO_HZ && center_us == SKY_SERVO_CENTER_US,
          "servo starts at configured center after motor PWM init");
    steer_us = servo_ok ? center_us : 0u;
    return servo_ok;
}

void sky_servo_pwm_write_us(uint16_t pulse_us)
{
    CHECK(servo_ok && steer_us && pulse_us >= SKY_SERVO_MIN_US && pulse_us <= SKY_SERVO_MAX_US,
          "only calibrated pulses may reach servo PWM");
    ++steer_writes;
    steer_us = pulse_us;
}

static void boot(uint32_t t_us, uint8_t ready)
{
    now_us = t_us;
    pwm_ok = ready;
    samples = 0u;
    configured = 0u;
    s2 = 0u;
    s5 = 0u;
    steering_keys = 0u;
    steer_us = 0u;
    steer_writes = 0u;
    memset(&g_sky_log_hub, 0, sizeof(g_sky_log_hub));
    memset(&g_sky_links, 0, sizeof(g_sky_links));
    /* Simulated CPU2 has no sensor task to replace a previous test's snapshot. */
    sky_dl1b_sample_t waiting = { .status = DL1B_WAIT };
    sky_front_post(&waiting);
    sky_worker_init(&worker, now_us);
    sky_bench_init(&bench);
    sky_worker_services(&worker, now_us);
    CHECK(configured == 15u, "all four mainboard buttons are configured");
    CHECK(bench.speed.target_rpm == SKY_SPEED_TARGET_RPM && !bench.speed.request_pm,
          "configured target is loaded without output");
    /* 固定回归工况，允许单独更改固件的上电目标。 */
    sky_speed_set_target_rpm(&bench.speed, 2000);
}

static void advance(uint32_t delta_us, uint8_t pressed)
{
    if (mock_imu.online && delta_us == 1000u)
    {
        /* 只在模拟真实 SPI 时运行两次节拍之间的 CPU0 主循环。 */
        for (uint32_t i = 10u; i < delta_us; i += 10u) { sky_bench_poll(&bench, now_us + i); }
    }
    now_us += delta_us;
    s2 = pressed;
    sky_worker_gps(&worker, now_us);
    sky_bench_poll(&bench, now_us);
    sky_worker_services(&worker, now_us);
}

static void sample_ms(uint32_t ms, uint8_t pressed)
{
    for (uint32_t i = 0u; i < ms; ++i)
    {
        advance(1000u, pressed);
    }
}

/* 每次 1 ms 任务只读 TIM 留下的最后一组周期/高电平计数。 */
static void capture(uint32_t period, uint32_t high, uint8_t forward, uint8_t pressed)
{
    next_capture = (sky_speed_capture_t){ .period_ticks = period, .high_ticks = high,
                                          .dir_high = forward, .status = SKY_CAPTURE_NEW };
    advance(1000u, pressed);
}

static void speed_ms(uint32_t ms, uint32_t rpm, uint8_t pressed)
{
    uint32_t hz = rpm * 19u / 20u;
    uint32_t ticks = (capture_clock + hz / 2u) / hz;
    for (uint32_t i = 0u; i < ms; ++i)
    {
        capture(ticks, ticks / 2u, !SKY_SPEED_EXPECT_REVERSE, pressed);
    }
}

static void test_key_events(void)
{
    boot(0u, 1u);
    sample_ms(60u, 1u);   /* 上电按住 */
    sample_ms(19u, 0u);
    sample_ms(30u, 1u);
    CHECK(!bench.key_armed && !writes, "boot requires a stable release");
    sample_ms(20u, 0u);
    sample_ms(19u, 1u);
    sample_ms(5u, 0u);
    CHECK(bench.key_armed && !writes, "short press ignored");
    sample_ms(20u, 1u);   /* 173 ms，下一次控制在 180 ms */
    CHECK(bench.press_pending && !writes, "latch event between control cycles");
    sample_ms(7u, 0u);
    CHECK(!bench.press_pending && pwm_pm == 1u, "consume press once even if already released");
    speed_ms(600u, 2000u, 1u);
    CHECK(bench.motor.state == SKY_BLDC_HOLD && bench.speed.mode == SKY_SPEED_PI,
          "held S2 cannot retrigger");
    CHECK(samples == 780u && bench.control_cycles == 78u, "tasks continue while held");
}

static void test_profile(uint32_t start_us)
{
    boot(start_us, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    for (uint32_t ms = 0u; ms < 300u; ++ms)
    {
        CHECKV(pwm_pm == 1u + ms / 5u, "ramp waveform at ms", ms);
        CHECK(bench.motor.state == SKY_BLDC_RAMP, "open-loop startup ramp");
        CHECK(bench.speed.ref_rpm == 50u * (1u + ms / 10u) && bench.speed.pi.integ == 0.0f,
              "reference ramp without integrating missing speed");
        sample_ms(1u, 0u);
    }
    sample_ms(100u, 0u);
    CHECK(bench.speed.mode == SKY_SPEED_START && bench.speed.ref_rpm == 2000u &&
          pwm_pm == 60u && bench.speed.limited, "bounded startup while waiting for feedback");
    speed_ms(4000u, 2000u, 0u);
    CHECK(bench.motor.state == SKY_BLDC_HOLD && bench.speed.mode == SKY_SPEED_PI && pwm_pm == 60u,
          "no output jump at zero-error handoff");
    CHECK(writes == 60u, "no redundant PWM updates");
    speed_ms(20u, 2000u, 1u);
    CHECK(bench.motor.state == SKY_BLDC_STOPPING && pwm_pm == 1u, "second press starts stop pulse");
    CHECK(bench.speed.mode == SKY_SPEED_OFF && !bench.speed.ref_rpm && bench.speed.pi.integ == 0.0f,
          "stop clears reference and PI");
    sample_ms(9u, 1u);
    CHECK(pwm_pm == 1u, "stop pulse still present after 9 ms");
    sample_ms(1u, 1u);
    CHECK(bench.motor.state == SKY_BLDC_IDLE && pwm_pm == 0u, "zero after 10 ms");
    sample_ms(100u, 1u);
    CHECK(writes == 62u && bench.app == SKY_APP_STANDBY, "no restart while pressed");
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    CHECK(pwm_pm == 1u && bench.motor.state == SKY_BLDC_RAMP, "restart from minimum");
}

static void test_stop_during_ramp(void)
{
    boot(UINT32_MAX - 144999u, 1u);  /* 停车脉冲中途发生 us 回绕 */
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    sample_ms(80u, 0u);
    CHECK(pwm_pm == 17u, "ramping after release");
    sample_ms(20u, 1u);
    CHECK(pwm_pm == 1u && bench.motor.state == SKY_BLDC_STOPPING, "stop preempts ramp");
    sample_ms(10u, 0u);
    CHECK(pwm_pm == 0u, "stop pulse survives wrap");
    sample_ms(500u, 0u);
    CHECK(pwm_pm == 0u && bench.control_cycles == 65u, "old ramp cannot resume");
}

static void test_skipped_ticks(void)
{
    boot(100u, 1u);
    advance(999u, 0u);
    CHECK(samples == 0u, "no early sample");
    advance(1u, 0u);
    sample_ms(19u, 0u);
    sample_ms(19u, 1u);
    advance(30500u, 1u);
    CHECK(samples == 40u && bench.missed_samples == 29u, "sample only once after a delay");
    CHECK(bench.control_cycles == 4u && !writes, "no replay or invented debounce samples");
    advance(499u, 1u);
    CHECK(samples == 40u, "no early resample");
    advance(1u, 1u);
    CHECK(samples == 41u && bench.control_cycles == 5u, "period phase preserved");
    sample_ms(20u, 1u);
    CHECK(pwm_pm == 1u, "start after real consecutive samples");
    advance(20000u, 0u);
    CHECK(pwm_pm == 3u && writes == 2u && bench.speed.ref_rpm == 100u,
          "20 ms still fresh without replaying missed control steps");
}

static void test_app_and_gate(void)
{
    sky_app_events_t events = { .ready = 1u, .start = 1u, .stop = 1u };
    CHECK(sky_app_step(SKY_APP_BOOT, events) == SKY_APP_SELF_TEST, "self-test before enabling");
    CHECK(sky_app_step(SKY_APP_STANDBY, events) == SKY_APP_STANDBY, "stop overrides start");
    CHECK(sky_app_step(SKY_APP_RUN, events) == SKY_APP_STANDBY, "stop takes priority in RUN");
    events.stop = 0u;
    events.finished = 1u;
    CHECK(sky_app_step(SKY_APP_RUN, events) == SKY_APP_FINISHED, "finish disables running");
    CHECK(sky_app_step(SKY_APP_FINISHED, events) == SKY_APP_FINISHED, "finish ignores start");
    events.reset = 1u;
    CHECK(sky_app_step(SKY_APP_FINISHED, events) == SKY_APP_STANDBY, "reset only to standby");
    events.fault = 1u;
    CHECK(sky_app_step(SKY_APP_RUN, events) == SKY_APP_FAULT, "fault overrides all events");

    sky_gate_t gate = { .fault = SKY_FAULT_NONE };
    sky_gate_publish(&gate, 0u, SKY_APP_STANDBY, 0u, 80u, 0);
    CHECK(!gate.cmd.drive_mode && !gate.cmd.drive_value, "standby denies nonzero request");
    sky_gate_publish(&gate, 10u, SKY_APP_RUN, 1u, 80u, 0);
    CHECK(!gate.cmd.drive_mode && !gate.cmd.drive_value, "stop vetoes a run request");
    sky_gate_publish(&gate, 20u, SKY_APP_RUN, 0u, 900u, 0);
    CHECK(gate.cmd.drive_mode && gate.limited && gate.cmd.drive_value == 400, "bench cap");
    sky_gate_check(&gate, 20020u, 1u, 1u, 1u, 0u);
    CHECK(!gate.fault, "fresh through 20 ms");
    sky_gate_check(&gate, 20021u, 1u, 1u, 1u, 0u);
    CHECK(gate.fault == SKY_FAULT_TIMEOUT && !gate.cmd.drive_mode, "timeout at 20 ms + 1 us");
    sky_gate_publish(&gate, 20022u, SKY_APP_RUN, 0u, 80u, 0);
    CHECK(!gate.cmd.drive_mode && !gate.cmd.drive_value, "cannot overwrite a trip");
    CHECK(!sky_gate_acknowledge(&gate, 1u, 1u), "must apply zero before reset");
    CHECK(!sky_gate_acknowledge(&gate, 0u, 0u), "must be healthy before reset");
}

static void test_timeout_recovery(void)
{
    uint32_t code, timestamp;
    boot(UINT32_MAX - 50000u, 1u);
    CHECK(bench.app == SKY_APP_SELF_TEST, "initial state");
    sample_ms(20u, 0u);
    CHECK(bench.app == SKY_APP_STANDBY && !pwm_pm, "ready but not authorized");
    sample_ms(20u, 1u);
    CHECK(bench.app == SKY_APP_RUN && bench.gate.cmd.seq == 4u, "run by fresh press");
    advance(21000u, 1u); /* 跨时钟回绕，超时恰逢新的控制节拍 */
    uint32_t trip_us = now_us;
    CHECK(bench.app == SKY_APP_FAULT && bench.gate.fault == SKY_FAULT_TIMEOUT,
          "check old command before refresh");
    CHECK(!pwm_pm && bench.motor.state == SKY_BLDC_IDLE, "fault bypasses normal stop pulse");
    sample_ms(200u, 1u);
    CHECK(bench.app == SKY_APP_FAULT && !pwm_pm, "held key cannot clear fault");
    CHECK(strstr(uart_text, "fault=TIMEOUT") != NULL, "report latched cause");
    sample_ms(20u, 0u);
    sample_ms(30u, 1u);
    CHECK(bench.app == SKY_APP_STANDBY && !pwm_pm && !bench.gate.fault, "ack only");
    sample_ms(20u, 0u);
    sample_ms(30u, 1u);
    CHECK(bench.app == SKY_APP_RUN && pwm_pm, "restart requires another press");
    advance(30000u, 0u);
    CHECK(sky_log_first_fault(SKY_CORE_CPU0, &code, &timestamp) && timestamp == trip_us &&
          code == 0x0100u + SKY_FAULT_TIMEOUT, "first cause retained after a second trip");

    boot(0u, 1u);
    sample_ms(21u, 0u);
    sample_ms(20u, 1u);
    CHECK(bench.press_pending, "pending start before delay");
    advance(30000u, 1u);
    sample_ms(80u, 1u);
    CHECK(!writes && bench.app == SKY_APP_STANDBY, "no replay of stale start");

    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    sample_ms(50u, 0u);
    sample_ms(20u, 1u);
    CHECK(bench.motor.state == SKY_BLDC_STOPPING, "normal stop in progress");
    advance(25000u, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_TIMEOUT && !pwm_pm, "stale stop pulse inhibited");
}

static void ui_key(uint8_t key, unsigned ms)
{
    steering_keys = key & 6u;
    s5 = (key & 8u) != 0;
    sample_ms(ms, key & 1u);
}

static void test_menu(void)
{
    boot(0u, 1u);
    sky_menu_enable(&bench);
    ui_key(1, 100);
    CHECK(bench.menu.page == UI_CAMERA && bench.app == SKY_APP_STANDBY, "held S2 at boot");
    ui_key(0, 30); ui_key(1, 40);
    CHECK(bench.menu.page == UI_SENSORS && !pwm_pm, "S2 is navigation only");
    ui_key(0, 30); ui_key(SKY_KEY_RIGHT, 80);
    CHECK(worker.out.calibration == 1u && bench.calibration_seen == 1u &&
          !pwm_pm && steer_us == SKY_SERVO_CENTER_US, "CPU2 forwards one sensor calibration per press");
    ui_key(0, 30); ui_key(8, 40); ui_key(0, 30); ui_key(1, 100);
    CHECK(bench.menu.page == UI_MENU && bench.menu.selected == 7 && !pwm_pm, "wrap to map");
    for (unsigned i = 0; i < 4; ++i) { ui_key(0, 30); ui_key(1, 30); }
    ui_key(0, 30); ui_key(4, 100);
    CHECK(bench.menu.page == UI_DRIVE && steer_us == SKY_SERVO_CENTER_US, "enter does not steer");
    sky_panel_stamp_t old = { .generation = bench.menu.generation - 1u, .time_us = now_us, .page = UI_DRIVE };
    sky_panel_confirm(&old);
    ui_key(0, 30); ui_key(1, 50);
    CHECK(bench.app == SKY_APP_STANDBY && !pwm_pm, "no fresh display ack");
    sky_panel_stamp_t ack = { .generation = bench.menu.generation, .time_us = now_us, .page = UI_DRIVE,
                              .timed = bench.menu.timed };
    sky_panel_confirm(&ack);
    ui_key(1, 50);
    CHECK(bench.app == SKY_APP_STANDBY, "held key after display recovery");
    ui_key(0, 30); ui_key(2, 70);
    CHECK((SKY_SERVO_REVERSED ? steer_us > SKY_SERVO_CENTER_US : steer_us < SKY_SERVO_CENTER_US),
          "manual steering only in drive page");
    ui_key(0, 60); ui_key(1, 50);
    CHECK(bench.app == SKY_APP_RUN, "separate S2 starts");
    ui_key(0, 30); ui_key(4, 60);
    CHECK(bench.app != SKY_APP_RUN && bench.timer == TIMER_KEY && !pwm_pm && steer_us == SKY_SERVO_CENTER_US,
          "running S4 stops without steering");
    ui_key(0, 30); ui_key(8, 40);
    CHECK(bench.menu.page == UI_MENU, "back");
    ui_key(0, 30);
}

static void tap(uint8_t key)
{
    ui_key(0, 30);
    ui_key(key, 30);
}

static void display_ack(void)
{
    sky_panel_stamp_t ack = { .generation = bench.menu.generation, .time_us = now_us,
                              .timed = bench.menu.timed, .page = bench.menu.page, .trial = bench.menu.trial,
                              .trial_ready = bench.trial.block == TRIAL_READY };
    sky_panel_confirm(&ack);
}

static void test_timed_decel(void)
{
    /* The short, high-target case cannot fit two full ramps. Exercise the
       half-duration bound during open loop and the first valid capture. */
    for (unsigned scenario = 0; scenario < 4; ++scenario)
    {
        boot(UINT32_MAX - 350000u, 1u);
        sky_bench_enable_timer(&bench);
        bench.menu.timed = (sky_timed_config_t){10000u, 500u, 12u, 20u, 400u};
        sample_ms(20, 0); sample_ms(20, 1);
        CHECK(bench.timer == TIMER_RUN, "short timed run starts");
        sample_ms(240, 0);
        uint16_t prior = pwm_pm;
        CHECK(prior > 10u && !bench.speed.decel_steps, "first half can accelerate");
        sample_ms(10, 0);
        CHECK(bench.speed.decel_steps == 25 && pwm_pm < prior, "reserve half a short run");
        if (scenario == 0)
        {
            sample_ms(150, 0);
            CHECK(!pwm_pm && bench.gate.fault == SKY_FAULT_START_TIMEOUT,
                  "deceleration cannot mask startup timeout");
            continue;
        }
        speed_ms(30, 900, 0);
        CHECK(bench.speed.mode == SKY_SPEED_PI && pwm_pm < prior, "late feedback cannot reaccelerate");
        if (scenario == 1)
        {
            sample_ms(21, 0);
            CHECK(bench.gate.fault == SKY_FAULT_FB_LOST && !pwm_pm, "feedback loss cuts decel now");
        }
        else if (scenario == 2)
        {
            speed_ms(30, 900, 1);
            CHECK(bench.timer == TIMER_KEY && pwm_pm <= 1u, "manual stop preempts decel");
        }
        else
        {
            speed_ms(10, 450, 0);
            CHECK(bench.timer == TIMER_DONE && pwm_pm == 1u, "brake on valid low RPM");
            sample_ms(35, 0);
            CHECK(!bench.gate.fault && !pwm_pm && !bench.speed.decel_steps &&
                  !bench.speed.timed_duration_ms, "stationary loss after low-speed finish is normal");
        }
    }
}

static void test_timed(void)
{
    /* 90 ms into the ramp the shaft can already be above the 500 rpm reference. */
    sky_speed_t s;
    sky_speed_init(&s);
    sky_speed_set_target_rpm(&s, 1500);
    s.timed_start_pm = 60u;
    s.timed_max_pm = 80u;
    for (unsigned i = 0; i < 9; ++i)
    {
        sky_speed_step(&s, i * 10000u, 0, 0, i * 2u);
    }
    sky_speed_t fast = s;
    sky_speed_step(&s, 90000u, 1, 900u, 18u);
    CHECK(s.mode == SKY_SPEED_PI && s.request_pm == 18u && s.ref_rpm == 900u,
          "timed handoff below target preserves actual duty");
    sky_speed_step(&s, 100000u, 1, 900u, 18u);
    CHECK(s.ref_rpm == 950u, "resume normal ramp after timed handoff");
    sky_speed_step(&fast, 90000u, 1, 1700u, 18u);
    CHECK(fast.request_pm < 18u && fast.ref_rpm <= fast.target_rpm,
          "above target still reduces duty immediately");
    boot(UINT32_MAX - 3100000u, 1u);
    sky_menu_enable(&bench);
    tap(8); tap(2); tap(2); tap(4);
    CHECK(bench.menu.page == UI_SETUP && bench.menu.timed.rpm == 3000u &&
          bench.menu.timed.ms == 10000u, "timed defaults");
    for (unsigned i = 0; i < 20; ++i) { tap(2); }
    CHECK(bench.menu.timed.rpm == 1100u && !writes, "RPM floor and no drive on setup");
    tap(4);
    for (unsigned i = 0; i < 20; ++i) { tap(2); }
    CHECK(bench.menu.timed.ms == 500u && !writes, "duration floor");
    tap(8); tap(2); tap(4);
    CHECK(bench.menu.page == UI_DRIVE && !writes, "separate drive page");
    sky_panel_stamp_t wrong = { .generation = bench.menu.generation, .time_us = now_us, .page = UI_DRIVE,
                                .timed = SKY_TIMED_DEFAULT };
    sky_panel_confirm(&wrong);
    tap(1);
    CHECK(!writes && bench.app == SKY_APP_STANDBY, "display must confirm exact pair of settings");
    display_ack();
    tap(1);
    CHECK(bench.timer == TIMER_RUN && bench.speed.target_rpm == 1100u, "start with edited RPM");
    uint32_t start = bench.timed_start_us;
    worker.menu.timed.ms = 5000u;
    worker.menu.timed.rpm = 1500u;
    for (unsigned i = 0; i < 520 && now_us - start < 499000u; ++i)
    {
        if (!(i % 100u)) { display_ack(); }
        speed_ms(1, 1100, 1);
    }
    CHECK(now_us < start && bench.app == SKY_APP_RUN && bench.menu.timed.ms == 500u &&
          bench.speed.target_rpm == 1100u, "deadline across rollover, no mid-run reconfiguration");
    speed_ms(1, 1100, 1);
    CHECK(bench.timer == TIMER_DONE && bench.app == SKY_APP_STANDBY && !bench.gate.cmd.drive_value &&
          !bench.speed.request_pm && pwm_pm == 1u && steer_us == SKY_SERVO_CENTER_US,
          "deadline revokes request, resets PI, centers steering and starts neutral tail");
    speed_ms(10, 1100, 1);
    CHECK(!pwm_pm && bench.motor.state == SKY_BLDC_IDLE, "DC low after tail");
    display_ack();
    ui_key(1, 80);
    CHECK(bench.app == SKY_APP_STANDBY && !pwm_pm, "held start cannot retrigger");
    worker.menu.timed.ms = 60500u;
    ui_key(0, 30);
    display_ack();
    tap(1);
    CHECK(!pwm_pm && bench.app == SKY_APP_STANDBY, "reject invalid duration from CPU2");
    worker.menu.timed = (sky_timed_config_t)SKY_TIMED_DEFAULT;
    ui_key(0, 30);
    display_ack();
    tap(1);
    CHECK(bench.timer == TIMER_RUN, "fresh start required");
    speed_ms(470, 1200, 0);
    CHECK(bench.timer == TIMER_LINK && bench.app == SKY_APP_STANDBY && !pwm_pm,
          "stalled CPU1 stops before timer deadline");
    display_ack();
    tap(1);
    speed_ms(2, 3900, 0);
    speed_ms(48, 1200, 0);
    CHECK(bench.timer == TIMER_RUN && pwm_pm && bench.app == SKY_APP_RUN,
          "brief excursion between control ticks does not cancel timed drive");
    speed_ms(40, 1200, 1);
    CHECK(bench.timer == TIMER_KEY && !pwm_pm, "manual stop after excursion");
    display_ack();
    tap(1);
    start = bench.timed_start_us;
    sample_ms(350u, 0u); display_ack(); sample_ms(300u, 0u);
    CHECK(bench.timer == TIMER_RUN && pwm_pm == 120u, "default ramp reaches 12 percent before feedback");
    uint16_t prior = pwm_pm;
    while (now_us - start < 9999000u)
    {
        if ((now_us - start) % 100000u == 0u) { display_ack(); }
        speed_ms(1, 3000, 0);
        CHECK(bench.timer == TIMER_RUN, "valid feedback keeps default run active");
        uint32_t elapsed = now_us - start;
        if (elapsed < 9400000u) { CHECK(!bench.speed.decel_steps, "no premature slowdown"); }
        else if (elapsed % 10000u == 0u)
        {
            CHECK(bench.speed.decel_steps == 60u && bench.speed.ref_rpm ==
                  ((10000000u - elapsed) / 10000u - 1u) * 50u, "50 rpm reference steps");
            CHECK(pwm_pm <= prior && prior - pwm_pm <= 2 && pwm_pm >= 2u, "smooth drop at 120 per mille");
        }
        prior = pwm_pm;
    }
    CHECK(pwm_pm == 2u && strstr(uart_text, "ctrl=DECEL"), "explicit release before the neutral tail");
    speed_ms(1, 3000, 0);
    CHECK(bench.timer == TIMER_DONE && !bench.speed.request_pm, "default stops at 10000 ms");
    sample_ms(40u, 0u);
    display_ack();
    tap(1);
    start = bench.speed.started_us;
    CHECK(bench.app == SKY_APP_RUN, "new default start");
    while (now_us - start < 1999000u)
    {
        if ((now_us - start) % 100000u == 0u) { display_ack(); }
        sample_ms(1u, 0u);
    }
    CHECK(bench.app == SKY_APP_RUN && pwm_pm == 120u, "no early startup fault");
    sample_ms(1u, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_START_TIMEOUT && !pwm_pm,
          "no feedback cuts power at 2000 ms despite longer timer");
    uint32_t dt = capture_clock / driver_diag_hz(DD_TIMEOUT);
    capture(dt, dt / 5u, 0, 0); capture(dt, dt / 5u, 0, 0);
    CHECK(bench.pwm_rearm && bench.fault_driver_diag != DD_TIMEOUT,
          "later driver timeout does not replace startup fault snapshot");
    display_ack(); tap(1);
    CHECK(bench.app == SKY_APP_STANDBY && bench.pwm_rearm, "S2 only acknowledges CPU0");
    display_ack(); tap(1);
    CHECK(!pwm_pm && bench.app == SKY_APP_STANDBY, "stale driver telemetry cannot release lock");
    dt = capture_clock / driver_diag_hz(DD_READY);
    capture(dt, dt / 5u, 0, 1); capture(dt, dt / 5u, 0, 1);
    sample_ms(40u, 1u);
    CHECK(!bench.pwm_rearm && !pwm_pm, "ready does not replay a held start");
    display_ack(); tap(1);
    CHECK(bench.app == SKY_APP_RUN && pwm_pm, "fresh start after receiver ready");

    stored_timed = 15u | (4u << 5) | (6u << 9) | (8u << 13) | (6u << 17);
    boot(0u, 1u);
    sky_menu_enable(&bench);
    tap(8); tap(2); tap(2); tap(4);
    sky_timed_config_t legacy = {1500u, 2000u, 6u, 8u, 600u};
    CHECK(sky_timed_equal(bench.menu.timed, legacy), "V1 settings survive upgrade");
    for (unsigned i = 0; i < 12; ++i) { tap(1); }
    tap(4); tap(4); tap(1); tap(1); tap(1);
    CHECK(bench.menu.timed.start_pct == 8u, "start bounded by maximum");
    tap(2); tap(4); tap(2); tap(2);
    CHECK(bench.menu.timed.max_pct == 7u, "maximum cannot fall below start");
    tap(4); tap(1); tap(1); tap(1);
    CHECK(bench.menu.timed.timeout_ms == 900u && !writes, "timeout edited while stationary");
    tap(4); tap(8); tap(2); tap(4);
    wrong = (sky_panel_stamp_t){ .generation = bench.menu.generation, .time_us = now_us,
                                .page = UI_DRIVE, .timed = bench.menu.timed };
    wrong.timed.timeout_ms = 600u;
    sky_panel_confirm(&wrong);
    tap(1);
    CHECK(!writes && bench.app == SKY_APP_STANDBY, "reject stale timeout display");
    display_ack(); tap(1);
    start = bench.speed.started_us;
    sample_ms(400u, 0u);
    display_ack();
    worker.menu.timed.timeout_ms = 500u;
    while (now_us - start < 899000u) { sample_ms(1u, 0u); }
    CHECK(bench.app == SKY_APP_RUN && pwm_pm == 70u, "custom ramp and frozen timeout");
    sample_ms(1u, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_START_TIMEOUT && !pwm_pm, "custom timeout at 900 ms");

    boot(0u, 1u);
    sky_menu_enable(&bench);
    tap(8); tap(2); tap(2); tap(2); tap(4);
    worker.menu.timed = (sky_timed_config_t){2700u, 2000u, 7u, 5u, 800u};
    ui_key(0, 40); display_ack(); tap(1);
    CHECK(!pwm_pm && bench.app == SKY_APP_STANDBY, "reject inverted duty limits");
    worker.menu.timed.start_pct = 3u;
    ui_key(0, 40); display_ack(); tap(1);
    sample_ms(200u, 0u);
    CHECK(pwm_pm == 30u, "start endpoint independent of high target");
    display_ack(); speed_ms(300u, 1100u, 0u);
    CHECK(pwm_pm == 50u, "custom PI ceiling");
    display_ack(); speed_ms(50u, 2600u, 0u);
    CHECK(bench.timer == TIMER_RUN, "higher target does not trip old threshold");
    speed_ms(50u, 3100u, 0u);
    CHECK(bench.timer == TIMER_RUN && pwm_pm && pwm_pm < 50u && bench.speed.timed_max_pm == 50u,
          "PI reduces output above target without cancelling timed drive");
    speed_ms(40u, 3100u, 1u);
    speed_ms(40u, 3100u, 0u);
    display_ack();
    speed_ms(30u, 3100u, 1u);
    CHECK(bench.timer == TIMER_RUN && bench.speed.mode == SKY_SPEED_PI,
          "existing feedback above target does not veto a new timed run");
    stored_timed = 0;
    timed_writes = 0;
    boot(0u, 1u);
    sky_menu_enable(&bench);
    tap(8); tap(2); tap(2); tap(4);
    tap(1); ui_key(1, 4800); /* RPM */
    tap(4); tap(1); ui_key(1, 6600); /* duration */
    tap(4); tap(4); tap(1); ui_key(1, 1800); /* maximum duty */
    tap(4); tap(1); ui_key(1, 2400); /* timeout */
    tap(4); tap(4); tap(4); tap(1); ui_key(1, 1800); /* starting duty */
    sky_timed_config_t expected = {10000u, 60000u, 30u, 40u, 5000u};
    CHECK(sky_timed_equal(worker.menu.timed, expected) && !timed_writes, "edit expanded limits without flash writes");
    tap(8);
    CHECK(worker.menu.timed_save == TIMED_SAVED && timed_writes == 1, "save once on exit");
    boot(0u, 1u);
    sky_menu_enable(&bench);
    CHECK(sky_timed_equal(worker.menu.timed, expected) && !pwm_pm, "restore five settings without starting");
    tap(8); tap(2); tap(2); tap(4); tap(8);
    CHECK(timed_writes == 1, "unchanged exit skips flash");
    tap(2); tap(4); display_ack(); tap(1);
    start = bench.timed_start_us;
    CHECK(bench.speed.target_rpm == 10000u && bench.speed.timed_timeout_ms == 5000u,
          "full timed target accepted independently of navigation limit");
    while (now_us - start < 4999000u)
    {
        if ((now_us - start) % 100000u == 0u) { display_ack(); }
        sample_ms(1u, 0u);
    }
    CHECK(pwm_pm == 300u && bench.timer == TIMER_RUN, "30 percent available through 4999 ms");
    sample_ms(1u, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_START_TIMEOUT && !pwm_pm, "timeout at 5000 ms");
    display_ack(); tap(1); display_ack(); tap(1);
    start = bench.timed_start_us;
    for (unsigned i = 0; i < 30; ++i) { display_ack(); speed_ms(100u, 600u, 0u); }
    CHECK(pwm_pm == 400u && bench.speed.ref_rpm == 10000u, "expanded closed loop limit");
    while (now_us - start < 59999000u)
    {
        if ((now_us - start) % 100000u == 0u) { display_ack(); }
        speed_ms(1u, 11000u, 0u);
    }
    CHECK(bench.timer == TIMER_RUN && pwm_pm && pwm_pm < 400u, "above target through 59999 ms");
    speed_ms(1u, 11000u, 0u);
    CHECK(bench.timer == TIMER_DONE && !bench.speed.timed_max_pm && !bench.gate.cmd.drive_value,
          "deadline clears the command and overrides at 60000 ms");
    boot(0u, 1u); sky_menu_enable(&bench);
    tap(8); tap(2); tap(2); tap(4); tap(2); timed_fail = 1; tap(8);
    CHECK(worker.menu.timed_save == TIMED_SAVE_FAILED && stored_timed == sky_timed_pack(expected),
          "save failure preserves last good settings");
    timed_fail = 0;
    stored_timed &= ~SKY_TIMED_V2;
    boot(0u, 1u);
    CHECK(sky_timed_equal(worker.menu.timed, (sky_timed_config_t)SKY_TIMED_DEFAULT), "bad record defaults");
    stored_timed = 0;
}

static void test_core_services(void)
{
    /* GPS runs twice per button period. Re-reading a snapshot must not count as another key sample. */
    boot(0u, 1u);
    sky_menu_enable(&bench);
    ui_key(0, 40);
    for (unsigned i = 0; i < 12; ++i)
    {
        sky_worker_gps(&worker, now_us + 500u);
        sky_worker_services(&worker, now_us + 500u);
        ui_key(SKY_KEY_DRIVE, 1);
    }
    CHECK(worker.menu.page == UI_CAMERA, "menu debounces unique CPU0 samples only");
    ui_key(SKY_KEY_DRIVE, 12);
    CHECK(bench.menu.page == UI_SENSORS, "menu state returned to CPU0");
    ui_key(0, 60);
    sky_panel_data_t panel;
    CHECK(sky_panel_get(&panel) && panel.page == UI_SENSORS &&
          panel.generation == bench.menu.generation, "CPU1 receives CPU2 menu generation");

    boot(0u, 1u);
    uint32_t base = UINT32_MAX - 900000u;
    for (unsigned i = 0; i < 3; ++i)
    {
        sky_meter_t m = { .start = base };
        sky_meter_add(&m, i, base, base + 100000u * (i + 1u), 1);
        sky_meter_add(&m, i, base + 100000u * (i + 1u), base + 1000000u, 0);
    }
    sample_ms(1300, 0);
    CHECK(strstr(uart_text, "cpu0_pm=100 peak0_us=100000") &&
          strstr(uart_text, "cpu1_pm=200 peak1_us=200000") &&
          strstr(uart_text, "cpu2_pm=300 peak2_us=300000"), "three load windows across wrap");
    uart_len = 0;
    sample_ms(2500, 0);
    CHECK(strstr(uart_text, "cpu0_pm=NA cpu1_pm=NA cpu2_pm=NA"), "expired CPU samples");
    for (unsigned i = 0; i < 1300; ++i)
    {
        now_us += 500u;
        sky_worker_gps(&worker, now_us);
    }
    CHECK(strstr(uart_text, " cpu0_link=STALE"), "CPU2 reports a frozen CPU0 independently");

    boot(0, 1);
    sky_menu_enable(&bench);
    worker.menu.page = worker.out.page = UI_DRIVE;
    sky_panel_stamp_t ack = { .generation = 1, .time_us = now_us, .page = UI_DRIVE, .timed = SKY_TIMED_DEFAULT };
    sky_panel_confirm(&ack);
    ui_key(0, 60); ui_key(1, 50);
    CHECK(bench.app == SKY_APP_RUN, "fresh drive page authorizes a local press");
    s2 = 0;
    for (unsigned i = 0; i < 50; ++i)
    {
        now_us += 1000u;
        sky_bench_poll(&bench, now_us);
    }
    CHECK(!bench.aux_fresh && bench.gps.state == SKY_GPS_STALE &&
          bench.app != SKY_APP_RUN && !pwm_pm, "CPU2 stall revokes menu drive and GPS");
    ui_key(1, 60);
    CHECK(bench.app != SKY_APP_RUN && !pwm_pm, "held S2 after CPU2 recovery cannot restart");
}

static void test_front_serial(void)
{
    boot(0u, 1u);
    sample_ms(200u, 0u);
#if SKY_DL1B_ENABLED
    sky_dl1b_sample_t s = { .front = { .distance_mm = 1234u, .valid = 1u,
        .t_capture_us = now_us }, .status = DL1B_OK };
    sky_front_post(&s);
    sample_ms(500u, 0u);
    CHECK(strstr(uart_text, "tof=OK front_mm=1234") &&
          strstr(uart_text, "tof=STALE front_mm=NA"), "range and stale range on UART");
    s.status = DL1B_BUS;
    s.front.valid = 0;
    sky_front_post(&s);
    sample_ms(300u, 0u);
    CHECK(strstr(uart_text, "tof=BUS front_mm=NA"), "no cached range on disconnect");
    s.status = DL1B_TIMEOUT;
    s.timeout_stage = DL1B_CAL;
    s.polls = 39;
    s.regs_ok = s.mux = 1;
    s.gpio = 2;
    s.mode = 64;
    sky_front_post(&s);
    sample_ms(300u, 0u);
    CHECK(strstr(uart_text, "tof=TIMEOUT front_mm=NA tof_diag=CAL,39,1,2,64,0"),
          "timeout stage, polls and register readback");
    s.prev_frame = 7; s.current_frame = 7; s.frame_history = 2;
    s.duplicate_count = 2; s.ready_count = 41; s.frame_interval_us = 80000;
    s.clear_state = DL1B_CLEAR_ASSERTED; s.recovery = DL1B_REC_LIGHT;
    s.raw_mm = 65535; s.status_byte = 137; s.reset_count = 3; s.xs_held = 0; s.xs_released = 1;
    sky_front_post(&s);
    sample_ms(300u, 0u);
    CHECK(strstr(uart_text, "tof_seq=7,7 tof_dup=2 tof_ready=41 tof_clr=1 tof_dt_us=80000 tof_rec=LIGHT"),
          "frame diagnostics and recovery stage on UART");
    CHECK(strstr(uart_text, "tof_raw_mm=65535 tof_status=137 tof_rst=3 tof_xs=0,1"), "hardware reset diagnostics on UART");
#else
    CHECK(strstr(uart_text, "tof=OFF front_mm=NA"), "disabled ranging");
#endif
}

static void test_serial(void)
{
    uart_room = 3u; /* 模拟每次只能接收少量字节 */
    boot(0u, 1u);
    /* 人为限速到 3 字节/ms，先等上电行发完，再留 20 ms 给待机行开头。 */
    sample_ms((worker.debug.length + uart_room - 1u) / uart_room + 20u, 0u);
    sample_ms(20u, 1u);
    sample_ms(590u, 0u); /* 启动反馈超时前，允许待机、缓升和恒定占空比行依次发送 */
    CHECK(strstr(uart_text, "app=STANDBY motor=IDLE en=0") != NULL, "standby UART line");
    CHECK(strstr(uart_text, "app=RUN motor=HOLD en=1 target_pm=60 duty_pm=60 fault=NONE ctrl=START") != NULL,
          "partial writes preserve complete fields");
    CHECK(strstr(uart_text, "\r\nV0.13 t_us=") != NULL, "serial record separators");

    uart_room = 0u; /* FIFO 持续满 */
    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    sample_ms(500u, 0u);
    CHECK(pwm_pm == 60u && worker.debug.dropped && uart_calls == 541u, "bounded UART work per poll");
    sample_ms(20u, 1u);
    sample_ms(10u, 0u);
    CHECK(!pwm_pm && bench.control_cycles == 57u, "blocked UART cannot delay stopping");
    uart_room = 12u;
    sample_ms(50u, 0u);
    CHECK(strstr(uart_text, "app=STANDBY motor=IDLE") != NULL, "resume with latest status");
    uart_ok = 0u;
    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    CHECK(!worker.debug.ready && !uart_calls && pwm_pm == 1u, "UART failure isolated");
    uart_ok = 1u;
}

/* 4 physical poles, 12 Hall transitions per mechanical revolution. Feed
   TC264's real conversion into the TC377 TIM decoder in both directions. */
static void test_bds3650_feedback(void)
{
    const uint32_t rpm[] = { 120u, 200u, 400u, 600u, 1100u, 1200u, 1500u, 1800u, 2400u };
    CHECK(POLEPAIRS == 1u && bldc_shaft_rpm(500000u) == 2000u,
          "5 ms Hall interval on a two-pole motor is 2000 shaft rpm");
    CHECK(!bldc_shaft_rpm(10000000u) && bldc_shaft_rpm(8928571u)==112u,
          "90 ms cutoff rejects 100 rpm but accepts 112 rpm");
    CHECK(bldc_shaft_rpm(0u) == 0u && bldc_shaft_rpm(9000000u) == 0u &&
          bldc_shaft_rpm(UINT32_MAX) == 0u, "zero and timed-out intervals do not report speed");
    CHECK(bldc_speed_signal(-1200) == -1140 && bldc_speed_signal(1200) == 1140,
          "1200 rpm gives 1140 Hz, direction on separate wire");
    CHECK(bldc_shaft_rpm(1100000u) == 909u && bldc_shaft_rpm(1250000u) == 800u,
          "real transitions remain measurable across the old 11 ms cutoff");
    CHECK(bldc_speed_signal(bldc_shaft_rpm(8999999u)) == 105,
          "slowest accepted Hall interval fits receiver frequency and freshness limits");
    CHECK(bldc_shaft_rpm(400000u) == 2500u && bldc_shaft_rpm(800000u) == 1250u,
          "missing one Hall transition halves reported RPM");
    for (unsigned pairs = 1; pairs <= 2; ++pairs)
    {
        boot(0, 1);
        for (uint32_t actual = 1100; actual <= 3000; ++actual)
        {
            uint32_t hall = 1000000000u / (pairs * actual);
            uint32_t hz = (uint32_t)bldc_speed_signal((int32_t)bldc_shaft_rpm(hall));
            if (!hz) { CHECK(0, "unexpected zero output"); break; }
            uint32_t atom = 100000000u / hz;
            uint32_t ticks = (uint32_t)((uint64_t)atom * capture_clock / 100000000u);
            capture(ticks, ticks/2u, 0, 0);
            capture(ticks, ticks/2u, 0, 0);
            uint32_t expected = actual * pairs / POLEPAIRS;
            CHECK(bench.feedback.valid && bench.feedback.rpm + 1u >= expected &&
                  bench.feedback.rpm <= expected + 1u, "full Hall-ATOM-TIM sweep within 1 RPM");
        }
    }
    for (unsigned direction = 0; direction < 2; ++direction)
    {
        boot(0, 1);
        for (unsigned i = 0; i < sizeof(rpm) / sizeof(rpm[0]); ++i)
        {
            uint32_t hall = (uint32_t)(6000000000ULL / (6u * rpm[i]));
            int32_t shaft = (int32_t)bldc_shaft_rpm(hall);
            int32_t signed_hz = bldc_speed_signal(direction ? shaft : -shaft);
            uint32_t hz = (uint32_t)(signed_hz < 0 ? -signed_hz : signed_hz);
            CHECK(hz != 0u, "test speed must be measurable");
            if (!hz) { continue; }
            uint32_t period = capture_clock / hz;
            capture(period, period / 2u, direction, 0);
            capture(period, period / 2u, direction, 0);
            CHECK(bench.feedback.valid && bench.feedback.rpm == rpm[i] &&
                  bench.feedback.direction == (direction ? SKY_DIR_FORWARD : SKY_DIR_REVERSE) &&
                  !pwm_pm, "paired two-pole tachometer conversion");
        }
    }
}

static void test_feedback_measurements(void)
{
    sky_bldc_feedback_t *fb = &bench.feedback;
    boot(0,1);
    for (unsigned code=1; code<DD_COUNT; code++) {
        uint32_t ticks=100000000u/driver_diag_hz(code);
        capture(ticks,ticks/5,0,0);
        CHECK(!fb->valid && !fb->driver_diag,"single status is not speed or confirmed");
        capture(ticks,ticks/5,0,0);
        CHECK(!fb->valid && !fb->rpm && !fb->seq && fb->driver_diag==code,"driver status decoded");
        CHECK(!driver_diag_decode(100000000u,ticks,ticks/2),"speed pulse cannot be status");
    }
    sample_ms(16u,0u);
    CHECK(!fb->driver_diag,"stale status cleared");
    boot(UINT32_MAX - 12000u, 1u);
    sample_ms(5u, 0u);
    CHECK(!fb->valid && fb->state == SKY_FB_WAIT && fb->direction == SKY_DIR_UNKNOWN,
          "no signal at power-on is unknown");
    capture(52632u, 26316u, 1u, 0u);
    CHECK(!fb->valid && fb->state == SKY_FB_SYNC, "first period requires confirmation");
    capture(52632u, 26316u, 1u, 0u);
    CHECK(fb->valid && fb->frequency_hz == 1900u && fb->rpm == 2000u &&
          fb->direction == SKY_DIR_FORWARD, "1900 Hz represents 2000 forward RPM");
    uint32_t timestamp = fb->t_sample_us;
    sample_ms(20u, 0u);
    CHECK(fb->valid && fb->seq == 2u && fb->t_sample_us == timestamp,
          "no edge means no timestamp refresh, valid through 20 ms across wrap");
    sample_ms(1u, 0u);
    CHECK(!fb->valid && !fb->rpm && !fb->frequency_hz && fb->direction == SKY_DIR_UNKNOWN &&
          fb->state == SKY_FB_STALE, "stale sample cannot masquerade as fresh");
    capture(105263u, 52631u, 0u, 0u);
    CHECK(!fb->valid, "recovery needs a second period");
    capture(105263u, 52631u, 0u, 0u);
    CHECK(fb->valid && fb->rpm == 1000u && fb->direction == SKY_DIR_REVERSE,
          "950 Hz represents 1000 reverse RPM");
    next_capture.dir_high = 1u;
    sample_ms(1u, 0u);
    CHECK(!fb->valid && !fb->rpm, "direction edge cannot reinterpret an old speed");
    capture(100000u, 50000u, 1u, 0u);
    capture(100000u, 50000u, 0u, 0u);
    CHECK(!fb->valid, "alternating direction cannot qualify");
    capture(100000u, 50000u, 0u, 0u);
    CHECK(fb->valid && fb->rpm == 1053u, "round to nearest RPM");
    CHECK(writes == 0u, "feedback alone cannot authorize motion");

    next_capture.status = SKY_CAPTURE_ERROR;
    sample_ms(1u, 0u);
    CHECK(!fb->valid && fb->state == SKY_FB_BAD, "reject incoherent or overflowing capture");
    static const uint32_t bad[][2] = {
        {0u, 0u}, {100000u, 0u}, {100000u, 39000u}, {100000u, 61000u},
        {100000u, 100000u}, {100000u, UINT32_MAX}, {100u, 50u}, {4000000u, 2000000u},
        {UINT32_MAX, 99u}
    };
    for (unsigned i = 0u; i < sizeof(bad) / sizeof(bad[0]); ++i)
    {
        capture(bad[i][0], bad[i][1], 1u, 0u);
        CHECKV(!fb->valid && fb->state == SKY_FB_BAD && !fb->rpm, "invalid pulse pair", i);
    }
    capture(100000u, 50000u, 1u, 0u);
    next_capture.status = SKY_CAPTURE_NEW;
    advance(3000u, 0u);
    CHECK(!fb->valid && fb->state == SKY_FB_GAP, "discard latched data after a missed poll");
    capture(100000u, 50000u, 1u, 0u);
    CHECK(!fb->valid, "qualify again after skipped poll");
    capture_clock = 80000000u;
    boot(0u, 1u);
    capture(80000u, 40000u, 1u, 0u);
    capture(80000u, 40000u, 1u, 0u);
    CHECK(fb->frequency_hz == 1000u && fb->rpm == 1053u, "use actual TIM clock");
    capture_clock = 100000000u;
}

static void test_feedback_serial_and_s2(void)
{
    boot(0u, 1u);
    sample_ms(20u, 0u);
    for (unsigned i = 0u; i < 150u; ++i)
    {
        capture(52632u, 26316u, 1u, 0u);
    }
    CHECK(strstr(uart_text, "rpm=2000 dir=FWD fb_valid=1 hz=1900 fb=OK") != NULL,
          "forward feedback on UART");
    sample_ms(160u, 0u);
    CHECK(strstr(uart_text, "rpm=0 dir=UNK fb_valid=0 hz=0 fb=STALE") != NULL,
          "disconnect invalidates speed and direction on UART");
    CHECK(bench.app == SKY_APP_STANDBY && !writes, "standby observations never start drive");
    sample_ms(20u, 1u);
    speed_ms(550u, 1000u, 0u);
    CHECK(strstr(uart_text, "rpm=1000 dir=" RUN_DIR " fb_valid=1 hz=950 fb=OK") != NULL,
          "configured direction on UART");
    CHECK(strstr(uart_text, "ctrl=PI target_rpm=2000 ref_rpm=2000 speed_clip=") &&
          bench.speed.mode == SKY_SPEED_PI && pwm_pm > 1u, "speed reference and active PI on UART");
    speed_ms(30u, 1000u, 1u);
    CHECK(!pwm_pm && bench.app == SKY_APP_STANDBY && bench.feedback.rpm == 1000u,
          "second S2 stops drive, still observe coasting");
    capture_clock = 0u;
    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    CHECK(!pwm_pm && !bench.feedback.valid && strstr(uart_text, "fb=OFF") &&
          bench.gate.fault == SKY_FAULT_FB_INIT, "capture init failure inhibits PI startup");
    capture_clock = 100000000u;
}

static void test_speed_commands(void)
{
    boot(0u, 1u);
    CHECK(sky_speed_set_target_rpm(&bench.speed, INT32_MIN) == 0u, "negative speed cannot reverse drive");
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    CHECK(!pwm_pm && bench.app == SKY_APP_STANDBY, "zero target cannot start");
    CHECK(sky_speed_set_target_rpm(&bench.speed, INT32_MAX) == SKY_SPEED_MAX_RPM, "cap requested RPM");
    sample_ms(30u, 0u);
    CHECK(!writes, "target alone cannot grant motion");
    sample_ms(20u, 1u);
    sample_ms(250u, 0u);
    speed_ms(9u, 1200u, 0u); /* 5 ms 的执行器斜坡在接管前仍会更新一次 */
    uint16_t initial = pwm_pm;
    speed_ms(1u, 1200u, 0u);
    CHECK(bench.speed.mode == SKY_SPEED_PI && pwm_pm == initial, "PI takes over applied output");
    speed_ms(1500u, 1200u, 0u);
    CHECK(bench.speed.ref_rpm == SKY_SPEED_MAX_RPM && pwm_pm == SKY_SPEED_MAX_PM && bench.speed.limited,
          "sustained positive error reaches the cap");
    float frozen = bench.speed.pi.integ;
    speed_ms(1000u, 1200u, 0u);
    CHECK(bench.speed.pi.integ == frozen && frozen < 80.0f, "saturated output stops integral growth");
    speed_ms(10u, 3500u, 0u);
    CHECK(pwm_pm < SKY_SPEED_MAX_PM && bench.speed.pi.integ < frozen, "negative error unwinds immediately");
    sky_speed_set_target_rpm(&bench.speed, 1600);
    speed_ms(10u, 2000u, 0u);
    CHECK(bench.speed.ref_rpm == SKY_SPEED_MAX_RPM - SKY_SPEED_RAMP_RPM, "target change is ramped");
    speed_ms(300u, 2000u, 0u);
    CHECK(bench.speed.ref_rpm == 1600u, "reference reaches lower target");
    sky_speed_set_target_rpm(&bench.speed, 0);
    speed_ms(10u, 2000u, 0u);
    CHECK(bench.app == SKY_APP_STANDBY && pwm_pm == 1u && !bench.speed.request_pm &&
          bench.speed.pi.integ == 0.0f, "zero target stops without a long ramp");
    sky_speed_set_target_rpm(&bench.speed, 2000);
    sample_ms(100u, 0u);
    CHECK(!pwm_pm && bench.speed.mode == SKY_SPEED_OFF, "new nonzero target needs another press");
}

static void test_speed_faults(void)
{
    boot(UINT32_MAX - 100000u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    sample_ms(SKY_SPEED_START_TIMEOUT_MS - 1u, 0u);
    CHECK(bench.app == SKY_APP_RUN && pwm_pm == SKY_SPEED_START_MAX_PM, "limited startup across wrap");
    sample_ms(1u, 0u);
    CHECK(!pwm_pm && bench.gate.fault == SKY_FAULT_START_TIMEOUT &&
          bench.speed.mode == SKY_SPEED_OFF, "no indefinite open-loop drive without pulses");
    speed_ms(100u, 2000u, 0u);
    CHECK(bench.app == SKY_APP_FAULT && !pwm_pm && strstr(uart_text, "fault=START_TIMEOUT"),
          "feedback recovery cannot restart drive");
    sample_ms(30u, 1u);
    CHECK(bench.app == SKY_APP_STANDBY && !pwm_pm, "first S2 only clears startup fault");
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    CHECK(pwm_pm == 1u && bench.speed.mode == SKY_SPEED_START, "second press starts from minimum");
    steering_keys = SKY_KEY_LEFT;
    sample_ms(150u, 0u);
    speed_ms(200u, 1200u, 0u);
    CHECK(bench.speed.mode == SKY_SPEED_PI && bench.speed.pi.integ > 0.0f &&
          steer_us != SKY_SERVO_CENTER_US, "PI and steering both active before dropout");
    sample_ms(20u, 0u);
    CHECK(pwm_pm && bench.feedback.valid, "feedback is fresh through 20 ms");
    uint16_t before_loss = pwm_pm;
    sample_ms(1u, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_FB_LOST && !pwm_pm && !bench.gate.cmd.drive_mode &&
          !bench.speed.ref_rpm && bench.speed.pi.integ == 0.0f && steer_us == SKY_SERVO_CENTER_US,
          "first stale poll clears PI and drive and centers steering before next control tick");
    speed_ms(100u, 2000u, 0u);
    CHECK(bench.app == SKY_APP_FAULT && !pwm_pm && strstr(uart_text, "fault=FB_LOST"),
          "no automatic re-entry on a valid speed");
    CHECK(bench.fault_loss == SKY_LOSS_STALE && bench.fault_rpm == 1200u &&
          bench.fault_pm == before_loss, "freeze speed and actual PWM before shutdown");

    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    capture(52632u, 26316u, SKY_SPEED_EXPECT_REVERSE, 0u);
    capture(52632u, 26316u, SKY_SPEED_EXPECT_REVERSE, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_DIRECTION && !pwm_pm, "unexpected direction inhibits drive");

    boot(0u, 1u);
    sample_ms(20u, 0u);
    for (unsigned i = 0u; i < 20u; ++i)
    {
        capture(52632u, 26316u, SKY_SPEED_EXPECT_REVERSE, 1u);
    }
    CHECK(bench.gate.fault == SKY_FAULT_DIRECTION && !writes,
          "wrong direction already present at launch prevents even the first pulse");

    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    speed_ms(20u, 1200u, 0u);
    capture(52632u, 1000u, !SKY_SPEED_EXPECT_REVERSE, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_FB_LOST && !pwm_pm, "malformed pulse vetoes PI immediately");
    CHECK(bench.fault_loss == SKY_LOSS_WIDTH, "record pulse shape failure");

    boot(0u, 1u);
    sample_ms(20u, 0u); sample_ms(20u, 1u); speed_ms(20u, 1200u, 0u);
    next_capture.status = SKY_CAPTURE_ERROR;
    advance(1000u, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_FB_LOST && !pwm_pm &&
          bench.fault_loss == SKY_LOSS_CAPTURE, "unresolved capture error cuts drive immediately");

    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    speed_ms(20u, 1200u, 0u);
    advance(2000u, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_FB_LOST && !pwm_pm, "missed capture never drives with stale PI");
    CHECK(bench.fault_loss == SKY_LOSS_GAP, "record missed poll");

    boot(0u, 1u);
    sample_ms(20u, 0u); sample_ms(20u, 1u); speed_ms(20u, 1200u, 0u);
    uint32_t t = capture_clock / driver_diag_hz(DD_ACTIVE);
    capture(t,t/5u,!SKY_SPEED_EXPECT_REVERSE,0u);
    CHECK(bench.gate.fault == SKY_FAULT_FB_LOST && !pwm_pm && bench.fault_loss == SKY_LOSS_STATUS &&
          !bench.feedback.driver_diag && bench.fault_driver_diag == DD_ACTIVE,
          "first status pulse cuts drive without claiming a confirmed diagnostic");
    t = capture_clock / driver_diag_hz(DD_TIMEOUT);
    capture(t,t/5u,0u,0u); capture(t,t/5u,0u,0u);
    CHECK(bench.feedback.driver_diag == DD_TIMEOUT && bench.fault_loss == SKY_LOSS_STATUS &&
          bench.fault_driver_diag == DD_ACTIVE && bench.fault_rpm == 1200u,
          "secondary timeout preserves first loss reason and tentative code");
}

static void test_loaded_hall_start(void)
{
    bldc_hall_t hall = {0};
    CHECK(!bldc_hall_edge(&hall, 500000u), "first Hall edge only starts timing");
    CHECK(bldc_hall_edge(&hall, 250000u) == 4000u &&
          !bldc_hall_expired(&hall, 1099999u) && bldc_hall_expired(&hall, 1100000u),
          "high speed maintains the original 11 ms stop detection");
    CHECK(bldc_hall_expired(&hall, 9000000u) && !bldc_hall_edge(&hall, 1000u),
          "timer wrap after stopping cannot invent speed");
    boot(0, 1);
    sample_ms(20, 0); sample_ms(20, 1); sample_ms(180, 0);
    const unsigned gaps[] = { 10, 14, 12, 25, 50, 83, 89, 64, 89, 89 };
    unsigned remaining = 0, active_ticks = 0;
    for (unsigned i = 1; i < sizeof(gaps)/sizeof(gaps[0]); ++i)
    {
        /* The previous sector determines how long we can wait for the next. */
        unsigned rpm = bldc_hall_edge(&hall, gaps[i - 1u] * 100000u);
        unsigned hz = (unsigned)bldc_speed_signal((int32_t)rpm);
        CHECK(hz >= 50u, "loaded shaft still produces a measurable speed");
        if (!hz) { return; }
        unsigned ticks = capture_clock / hz;
        unsigned period_ms = (1000u + hz - 1u) / hz;
        for (unsigned ms = 1; ms <= gaps[i]; ++ms)
        {
            CHECK(!bldc_hall_expired(&hall, ms * 100000u), "loaded sector remains fresh");
            /* ATOM transfers new compares only at a complete period boundary. */
            if (!remaining) { remaining = period_ms; active_ticks = ticks; }
            if (--remaining == 0)
                capture(active_ticks, active_ticks / 2u, !SKY_SPEED_EXPECT_REVERSE, 0);
            else
                sample_ms(1, 0);
        }
        CHECK(bench.speed.mode == SKY_SPEED_PI && pwm_pm && !bench.gate.fault,
              "low speed under load keeps PI active");
    }
    CHECK(bldc_hall_expired(&hall, 9000000u), "stalled shaft expires despite repeated SPDOUT");
    unsigned t = capture_clock / driver_diag_hz(DD_ACTIVE);
    capture(t, t / 5u, !SKY_SPEED_EXPECT_REVERSE, 0);
    CHECK(!pwm_pm && bench.gate.fault == SKY_FAULT_FB_LOST, "stop on real Hall loss");
}

/* 假电机仅在主机测试中生成 TIM 输入。模拟起步死区、低速无脉冲及负载阶跃。 */
static void test_closed_loop_plant(void)
{
    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    float rpm = 0.0f;
    uint16_t unloaded = 0u, prior = pwm_pm;
    for (uint32_t ms = 1u; ms <= 6000u; ++ms)
    {
        float load = ms > 2000u && ms <= 4000u ? 800.0f : 0.0f;
        float steady = (float)pwm_pm * 50.0f - load;
        if ((rpm < 100.0f && pwm_pm < 30u) || steady < 0.0f)
        {
            steady = 0.0f;
        }
        rpm += (steady - rpm) / 150.0f;
        if (rpm < 1000.0f)
        {
            sample_ms(1u, 0u);
        }
        else
        {
            speed_ms(1u, (uint32_t)(rpm + 0.5f), 0u);
        }
        if (bench.app != SKY_APP_RUN)
        {
            CHECKV(0, "unexpected trip in nominal simulation at ms", ms);
            return;
        }
        if (ms % 10u == 0u)
        {
            CHECK(pwm_pm <= prior + SKY_SPEED_RISE_PM, "bounded PWM rise");
            prior = pwm_pm;
        }
        if (ms % 2000u == 0u)
        {
            printf("  plant t=%lu ms rpm=%.1f duty=%u/1000\n", (unsigned long)ms, rpm, (unsigned)pwm_pm);
            CHECK(bench.speed.mode == SKY_SPEED_PI && rpm > 1960.0f && rpm < 2040.0f,
                  "simulated speed settles within 2% after load change");
            if (ms == 2000u)
            {
                unloaded = pwm_pm;
            }
            else if (ms == 4000u)
            {
                CHECK(pwm_pm > unloaded, "load causes higher duty at the same target");
            }
            else
            {
                CHECK(pwm_pm <= unloaded + 1u, "removing load reduces duty");
            }
        }
    }
}

static const uint16_t left_us = SKY_SERVO_REVERSED ? SKY_SERVO_MAX_US : SKY_SERVO_MIN_US;
static const uint16_t right_us = SKY_SERVO_REVERSED ? SKY_SERVO_MIN_US : SKY_SERVO_MAX_US;

static void test_steering_limits(void)
{
    CHECK(sky_servo_pwm_ticks(390625u, 1500u) == 586u &&
          sky_servo_pwm_ticks(781250u, 1500u) == 1172u, "round pulse width at both FXCLK2 rates");
    CHECK(sky_servo_target_us(0) == SKY_SERVO_CENTER_US, "zero request gives center");
    CHECK(sky_servo_target_us(-500) == (left_us + SKY_SERVO_CENTER_US + SKY_SERVO_REVERSED) / 2u &&
          sky_servo_target_us(500) == (right_us + SKY_SERVO_CENTER_US + !SKY_SERVO_REVERSED) / 2u,
          "half travel rounds toward each endpoint");
    sky_gate_t gate = {0};
    sky_gate_publish(&gate, 0u, SKY_APP_SELF_TEST, 0u, 80u, 1000);
    CHECK(gate.cmd.steer_us == SKY_SERVO_CENTER_US, "self test holds center");
    sky_gate_publish(&gate, 1u, SKY_APP_STANDBY, 0u, 80u, INT32_MIN);
    CHECK(gate.cmd.steer_us == left_us && gate.steer_limited && !gate.cmd.drive_mode,
          "clip extreme left without enabling drive");
    sky_gate_publish(&gate, 2u, SKY_APP_RUN, 0u, 80u, INT32_MAX);
    CHECK(gate.cmd.steer_us == right_us && gate.steer_limited && gate.cmd.drive_value == 80,
          "clip extreme right independently");
    sky_gate_publish(&gate, 3u, SKY_APP_RUN, 1u, 80u, -1000);
    CHECK(gate.cmd.steer_us == SKY_SERVO_CENTER_US && !gate.steer_limited, "stop forces center");
    sky_gate_publish(&gate, 4u, SKY_APP_FINISHED, 0u, 80u, -1000);
    CHECK(gate.cmd.steer_us == SKY_SERVO_CENTER_US, "finished forces center");

    boot(0u, 1u);
    sky_gate_publish(&gate, 5u, SKY_APP_STANDBY, 0u, 0u, -1000);
    sky_servo_apply(&bench.servo, 20005u, &gate.cmd);
    CHECK(steer_us == left_us && !gate.steer_limited, "endpoint is legal through 20 ms");
    sky_servo_apply(&bench.servo, 20006u, &gate.cmd);
    CHECK(steer_us == SKY_SERVO_CENTER_US, "stale command returns to center");
    sky_servo_apply(&bench.servo, 5u, &gate.cmd);
    gate.cmd.steer_us = 0u;
    sky_servo_apply(&bench.servo, 6u, &gate.cmd);
    CHECK(steer_us == SKY_SERVO_CENTER_US, "malformed pulse returns to center");
}

static void test_mainboard_pins(void)
{
    boot(0u, 1u);
    sample_ms(140u, 0u);
    CHECK(strstr(uart_text, "keys=0000 "), "all released");
    steering_keys = 2u;
    sample_ms(140u, 0u);
    CHECK(steer_us == left_us && strstr(uart_text, "keys=0100 "), "S3 P20.7 left");
    steering_keys = 4u;
    sample_ms(140u, 0u);
    CHECK(steer_us == right_us && strstr(uart_text, "keys=0010 "), "S4 P11.2 right");
    steering_keys = 6u;
    sample_ms(140u, 0u);
    CHECK(steer_us == SKY_SERVO_CENTER_US && strstr(uart_text, "keys=0110 "), "S3 + S4 center");
    steering_keys = 0u;
    sample_ms(30u, 0u);
    s5 = 1u;
    sample_ms(140u, 0u);
    CHECK(steer_us == SKY_SERVO_CENTER_US && !writes && strstr(uart_text, "keys=0001 "),
          "S5 P11.3 never moves servo or starts motor");
#if SKY_Z129_MODE == SKY_Z129_OFF
    CHECK(bench.angle.state == SKY_ANGLE_OFF && bench.angle.cal == SKY_CAL_IDLE &&
          strstr(uart_text, "keys=0001 enc=OFF raw=NA zero=NA angle_deg=NA angle_valid=0 angle=OFF cal=IDLE imu="),
          "S5 with no encoder, no fabricated angle");
#endif
    s5 = 0u;
    sample_ms(30u, 0u);
    sample_ms(140u, 1u);
    CHECK(bench.app == SKY_APP_RUN && strstr(uart_text, "keys=1000 "), "S2 P20.6 starts");
    sample_ms(30u, 0u);
    sample_ms(30u, 1u);
    CHECK(bench.app == SKY_APP_STANDBY && !pwm_pm, "second S2 stops");
}

static void test_steering_keys(void)
{
    boot(0u, 1u);
    steering_keys = SKY_KEY_LEFT;
    sample_ms(50u, 0u);
    CHECK(steer_us == SKY_SERVO_CENTER_US && !steer_writes, "held key at boot ignored");
    steering_keys = 0u;
    sample_ms(20u, 0u);
    steering_keys = SKY_KEY_LEFT;
    sample_ms(19u, 0u);
    CHECK(!bench.steer_keys.request_pm && !steer_writes, "debounce left");
    sample_ms(51u, 0u);
    CHECK(steer_us == left_us && steer_writes == 1u && !writes, "hold left in standby");
    steering_keys = SKY_KEY_LEFT | SKY_KEY_RIGHT;
    sample_ms(10u, 0u);
    steering_keys = SKY_KEY_RIGHT;
    sample_ms(40u, 0u);
    CHECK(steer_us == SKY_SERVO_CENTER_US && steer_writes == 2u, "conflict needs full release");
    steering_keys = 0u;
    sample_ms(20u, 0u);
    steering_keys = SKY_KEY_RIGHT;
    sample_ms(20u, 0u);
    CHECK(steer_us == right_us && !writes, "right takes effect at debounce boundary, independent of UART");
    sample_ms(80u, 0u); /* 允许前一行发完，再检查新一行，不把串口传输时间计入舵机响应。 */
    CHECK(steer_us == right_us && !writes && strstr(uart_text, "steer=RIGHT steer_us="),
          "right in standby reports logical direction without driving");
    steering_keys = 0u;
    sample_ms(10u, 0u);
    CHECK(steer_us == SKY_SERVO_CENTER_US && !pwm_pm, "release centers at next control tick");

    steering_keys = SKY_KEY_LEFT;
    sample_ms(19u, 0u);
    advance(2000u, 0u);
    sample_ms(39u, 0u);
    CHECK(bench.missed_samples == 1u && steer_us == SKY_SERVO_CENTER_US && !bench.gate.fault,
          "missed sample cancels turn until release without inventing a timeout");
    steering_keys = 0u;
    sample_ms(20u, 0u);
    steering_keys = SKY_KEY_LEFT;
    sample_ms(20u, 0u);
    CHECK(steer_us == left_us, "stable release allows steering again");
}

static void test_steering_with_drive(void)
{
    boot(0u, 1u);
    sample_ms(20u, 0u);
    steering_keys = SKY_KEY_LEFT;
    sample_ms(20u, 1u);
    CHECK(steer_us == left_us && pwm_pm == 1u, "steer and start together");
    speed_ms(140u, 2000u, 0u);
    CHECK(strstr(uart_text, "rpm=2000 dir=" RUN_DIR " fb_valid=1 hz=1900 fb=OK steer=LEFT steer_us=") &&
          strstr(uart_text, "steer_clip=0 miss=0 drop="), "feedback and steering share complete records");
    steering_keys = SKY_KEY_RIGHT;
    speed_ms(10u, 2000u, 0u);
    CHECK(steer_us == SKY_SERVO_CENTER_US, "drop old request during direction change");
    speed_ms(10u, 2000u, 0u);
    CHECK(steer_us == right_us && bench.speed.mode == SKY_SPEED_PI && bench.speed.ref_rpm == 850u,
          "turn without disturbing the speed ramp");
    uart_room = 0u;
    speed_ms(20u, 2000u, 1u);
    CHECK(steer_us == SKY_SERVO_CENTER_US && bench.motor.state == SKY_BLDC_STOPPING,
          "S2 stop centers with right still held and UART blocked");
    sample_ms(50u, 0u);
    uart_room = 12u;
    CHECK(!pwm_pm && bench.app == SKY_APP_STANDBY && steer_us == SKY_SERVO_CENTER_US,
          "held direction cannot override stop");
}

static void test_steering_faults(void)
{
    boot(UINT32_MAX - 50000u, 1u);
    sample_ms(20u, 0u);
    steering_keys = SKY_KEY_LEFT;
    sample_ms(20u, 0u);
    CHECK(steer_us == left_us, "standby steering active before timeout");
    advance(21000u, 0u);
    CHECK(bench.gate.fault == SKY_FAULT_TIMEOUT && steer_us == SKY_SERVO_CENTER_US && !pwm_pm,
          "timeout even when only steering is active");
    sample_ms(20u, 0u);
    sample_ms(30u, 1u);
    CHECK(bench.app == SKY_APP_STANDBY && steer_us == SKY_SERVO_CENTER_US && !pwm_pm,
          "fault reset requires fresh steering and drive requests");

    servo_ok = 0u;
    boot(0u, 1u);
    sample_ms(20u, 0u);
    steering_keys = SKY_KEY_RIGHT;
    sample_ms(50u, 1u);
    CHECK(bench.gate.fault == SKY_FAULT_SERVO_INIT && !steer_writes && !writes &&
          strstr(uart_text, "fault=SERVO_INIT") && strstr(uart_text, "steer=OFF steer_us=0"),
          "servo PWM init failure inhibits both actuators and is reported");
    servo_ok = 1u;
}

#if SKY_Z129_MODE != SKY_Z129_OFF
static void press_s5(void)
{
    s5 = 1u;
    sample_ms(20u, 0u);
    s5 = 0u;
}

static void test_angle_calibration(void)
{
    sky_steer_angle_t *a = &bench.angle;
    boot(0u, 1u);
    encoder_raw = (uint16_t)(SKY_Z129_MODULUS - 1u);
    s5 = 1u;
    sample_ms(60u, 0u);
    CHECK(a->cal == SKY_CAL_IDLE && a->seq && a->raw == encoder_raw, "no S5 event on boot hold");
#if SKY_Z129_ZERO_RAW < 0
    CHECK(a->state == SKY_ANGLE_NO_ZERO && !a->valid, "no apparent zero before calibration");
#else
    CHECK(a->calibrated && a->zero == SKY_Z129_ZERO_RAW, "use configured absolute zero at boot");
#endif
    s5 = 0u;
    sample_ms(20u, 0u);
    s5 = 1u;
    sample_ms(19u, 0u);
    CHECK(a->cal == SKY_CAL_IDLE, "debounce S5");
    sample_ms(1u, 0u);
    sample_ms(95u, 0u);
    CHECK(a->cal == SKY_CAL_BUSY && !a->cal_count, "settling time before zero capture");
    for (unsigned i = 0u; i < 40u; ++i)
    {
        encoder_raw = (uint16_t)((i & 1u) ? SKY_Z129_MODULUS - 1u : 1u);
        sample_ms(5u, 0u);
    }
    encoder_raw = 0u;
    sample_ms(60u, 0u);
    CHECK(a->cal == SKY_CAL_DONE && a->calibrated && !a->zero &&
          a->cal_count == SKY_Z129_ZERO_SAMPLES, "wrap-aware mean and one event per hold");
    CHECK(!writes && !steer_writes && !bench.gate.fault, "calibration never drives any actuator");
    s5 = 0u;
#if SKY_Z129_CPR == 0
    sample_ms(150u, 0u);
    CHECK(a->state == SKY_ANGLE_SCALE && !a->valid && strstr(uart_text, "angle_deg=NA angle_valid=0 angle=SCALE"),
          "unknown pulse scale never yields an angle");
#elif SKY_Z129_CPR == 4096 || SKY_Z129_CPR == 1024
    CHECK(a->valid && !a->angle_cdeg, "zero even at the wrap boundary");
    encoder_raw = (uint16_t)(SKY_Z129_CPR / 8u);
    sample_ms(150u, 0u);
    CHECK(a->valid && a->angle_cdeg == (SKY_Z129_REVERSED ? -4500 : 4500), "one eighth turn");
    encoder_raw = (uint16_t)(SKY_Z129_MODULUS - SKY_Z129_CPR / 8u);
    sample_ms(150u, 0u);
    CHECK(a->valid && a->angle_cdeg == (SKY_Z129_REVERSED ? 4500 : -4500), "signed angle through wrap");
    CHECK(strstr(uart_text, "angle_deg=-45.00 angle_valid=1 angle=OK cal=DONE imu=") &&
          strstr(uart_text, "angle_deg=45.00 angle_valid=1 angle=OK cal=DONE imu="),
          "complete signed angle telemetry without truncation");
    encoder_raw = (uint16_t)(3u * SKY_Z129_CPR / 8u);
    sample_ms(15u, 0u);
    CHECK(a->state == SKY_ANGLE_RANGE && !a->valid && !a->angle_cdeg, "reject implausible angle");
#endif
    encoder_raw = 200u;
    sample_ms(25u, 0u);
    press_s5();
    sample_ms(140u, 0u);
    CHECK(a->cal == SKY_CAL_BUSY && a->cal_count > 0u, "collect distinct new samples");
    encoder_raw = 230u;
    sample_ms(25u, 0u);
    CHECK(a->cal == SKY_CAL_REJECT && a->calibrated && a->zero == 0u, "moving encoder retains old zero");
    press_s5();
    sample_ms(300u, 0u);
    CHECK(a->zero == 230u && a->cal == SKY_CAL_DONE, "update center only after stable window");
    press_s5();
    steering_keys = SKY_KEY_LEFT;
    sample_ms(25u, 0u);
    CHECK(a->cal == SKY_CAL_REJECT && a->zero == 230u && steer_us == left_us, "steer cancels calibration");
    steering_keys = 0u;
    sample_ms(30u, 0u);
    press_s5();
    advance(3000u, 0u);
    CHECK(a->cal == SKY_CAL_REJECT && a->zero == 230u, "missed polls invalidate calibration window");
}

static void test_angle_io(void)
{
    sky_steer_angle_t *a = &bench.angle;
    boot(UINT32_MAX - 100000u, 1u);
    sample_ms(20u, 0u);
    press_s5();
    sample_ms(300u, 0u);
    CHECK(a->calibrated && a->cal == SKY_CAL_DONE, "calibration across timer wrap");
#if SKY_Z129_MODE == SKY_Z129_SPI
    encoder_reg = 0u;
    sample_ms(50u, 0u);
    CHECK(!a->valid && a->state == SKY_ANGLE_CHECK, "all-low MISO rejected");
    encoder_reg = 0xffu;
    encoder_raw = 4095u;
    sample_ms(50u, 0u);
    CHECK(!a->valid && a->state == SKY_ANGLE_CHECK && strstr(uart_text, "raw=NA zero=0 angle_deg=NA"),
          "failed register checks cannot publish an angle");
    encoder_reg = SKY_Z129_REG6_EXPECTED;
    send_ok = 0u;
    sample_ms(20u, 0u);
    CHECK(a->state == SKY_ANGLE_IO && !a->valid, "TX unavailable");
    send_ok = 1u;
#endif
    encoder_raw = 12u;
    sample_ms(30u, 0u);
    CHECK(a->raw == 12u && a->calibrated, "recover without losing center");
    encoder_result = SKY_Z129_NONE;
    uint32_t seq = a->seq;
    sample_ms(40u, 0u);
    CHECK(!a->valid && a->state == SKY_ANGLE_STALE && a->seq == seq, "late data cannot refresh angle");
    encoder_raw = 24u;
    encoder_result = SKY_Z129_DATA;
    sample_ms(20u, 0u);
    CHECK(a->raw == 24u && a->seq > seq, "use only fresh complete sample after timeout");
    press_s5();
    sample_ms(150u, 0u);
    encoder_result = SKY_Z129_IO;
    sample_ms(20u, 0u);
    CHECK(!a->valid && a->cal == SKY_CAL_REJECT && !a->zero, "I/O failure preserves prior zero");
    steering_keys = SKY_KEY_RIGHT;
    sample_ms(20u, 1u);
    speed_ms(150u, 2000u, 0u);
    CHECK(bench.speed.mode == SKY_SPEED_PI && steer_us == right_us && !bench.gate.fault,
          "encoder I/O errors cannot block PI or steering");
    encoder_result = SKY_Z129_DATA;
    s5 = 1u;
    speed_ms(150u, 2000u, 0u);
    CHECK(a->cal == SKY_CAL_REJECT && !a->zero && a->raw == 24u && bench.app == SKY_APP_RUN,
          "S5 cannot re-zero in RUN");
    CHECK(strstr(uart_text, "rpm=2000 dir=" RUN_DIR " fb_valid=1 hz=1900 fb=OK steer=RIGHT") &&
          strstr(uart_text, "raw=24 zero=0 angle_deg="), "combined encoder, servo and RPM telemetry");
    encoder_result = SKY_Z129_NONE;
    speed_ms(30u, 2000u, 1u);
    CHECK(!pwm_pm && steer_us == SKY_SERVO_CENTER_US && bench.app == SKY_APP_STANDBY,
          "S2 stop while encoder is unresponsive");
    encoder_ok = 0u;
    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    speed_ms(80u, 2000u, 0u);
    CHECK(a->state == SKY_ANGLE_OFF && !a->valid && bench.speed.mode == SKY_SPEED_PI &&
          strstr(uart_text, "angle_valid=0 angle=OFF"), "encoder initialization isolated from drive");
    encoder_ok = 1u;
}

#endif

#if SKY_IMU_ENABLED
static void test_imu_stream(void)
{
    sky_imu_t *imu = &bench.imu;
    mock_imu.online = 1u;
    boot(UINT32_MAX - 950000u, 1u);
    sample_ms(700u, 0u);
    CHECK(mock_imu.reset && mock_imu.bytes == 8192u && mock_imu.committed && mock_imu.power == 0x0Eu &&
          !memcmp(mock_imu.setup, "\xAB\x02\xAB\x00", 4u), "full IMU upload, range and ODR");
    CHECK(imu->valid && imu->cal == SKY_IMU_CAL_AUTO && !imu->gyro_zero && !imu->acc_zero,
          "automatic gyro zero starts on fresh samples");
    CHECK(!bench.attitude.valid &&
          strstr(uart_text, "att_valid=0 yaw_ref=0 roll_deg=NA pitch_deg=NA yaw_deg=NA"),
          "uncalibrated gyro does not publish a heading");
    CHECK(imu->acc_mg[0] == 10 && imu->acc_mg[1] == -20 && imu->acc_mg[2] == 1010 &&
          imu->gyro_mdps[0] == 976 && imu->gyro_mdps[1] == -488, "axis order, sign and physical units");
    uint32_t seq = imu->seq;
    mock_imu.raw[3] = 100;
    sample_ms(50u, 0u);
    CHECK(!imu->samples && !imu->gyro_zero, "motion resets automatic window");
    mock_imu.raw[3] = 16;
    sample_ms(950u, 0u);
    CHECK(!imu->gyro_zero && imu->seq == seq + 200u && imu->samples == 190u, "200 Hz across wrap");
    sample_ms(140u, 0u);
    CHECK(imu->valid && imu->gyro_zero && !imu->acc_zero && imu->cal == SKY_IMU_CAL_DONE &&
          imu->gyro_mdps[0] == 0 && imu->gyro_mdps[1] == 0 && imu->acc_mg[2] == 1010 &&
          strstr(uart_text, "acc_mg=10,-20,1010 gyro_mdps=0,0,0 acc_bias_mg=NA gyro_bias_mdps=976,-488,0 att_valid=1"),
          "automatic bias correction retains gravity and complete UART line");
    CHECK(bench.attitude.valid && bench.attitude.yaw_ref == 1u &&
          strstr(uart_text, "att_valid=1 yaw_ref=1 roll_deg=-1.13 pitch_deg=0.57 yaw_deg=0.00"),
          "initial tilt from the complete calibration window, signed degrees");
    mock_imu.raw[0] = -4096;
    mock_imu.raw[4] = -172;
    mock_imu.raw[5] = 328;
    sample_ms(155u, 0u);
    CHECK(imu->acc_mg[0] == -1000 && imu->gyro_mdps[1] == -10000 && imu->gyro_mdps[2] == 20000 &&
          strstr(uart_text, "acc_mg=-1000,-20,1010 gyro_mdps=0,-10000,20000"), "rotation after bias correction");
    seq = imu->seq;
    mock_imu.ready = 0x80u;
    sample_ms(160u, 0u);
    CHECK(imu->seq == seq && !imu->valid && imu->device.state == SKY_IMU_STALE &&
          strstr(uart_text, "imu=STALE imu_valid=0") && strstr(uart_text, "acc_mg=NA gyro_mdps=NA"),
          "one ready bit cannot refresh timestamp");
    CHECK(!bench.attitude.valid && strstr(uart_text, "att_valid=0 yaw_ref=1 roll_deg=NA pitch_deg=NA yaw_deg=NA"),
          "no stale angles on UART");
    mock_imu.ready = 0xC0u;
    sample_ms(15u, 0u);
    CHECK(imu->valid && imu->gyro_zero && imu->seq > seq, "fresh frames restore measurement");
    CHECK(!bench.attitude.valid, "restored moving samples need new alignment");
    CHECK(!bench.missed_samples && !writes && bench.control_cycles == 217u,
          "IMU SPI stepping does not invent ticks or start drive");
    mock_imu.online = 0u;
}

#if SKY_Z129_MODE == SKY_Z129_OFF
static void test_imu_rezero(void)
{
    sky_imu_t *imu = &bench.imu;
    mock_imu.online = 1u;
    boot(0u, 1u);
    s5 = 1u;
    sample_ms(1700u, 0u);
    CHECK(imu->gyro_zero && !imu->acc_zero, "boot hold never requests accelerometer calibration");
    s5 = 0u;
    sample_ms(25u, 0u);
    s5 = 1u;
    sample_ms(19u, 0u);
    CHECK(imu->cal == SKY_IMU_CAL_DONE, "S5 debounce");
    sample_ms(20u, 0u);
    CHECK(imu->cal == SKY_IMU_CAL_BUSY, "S5 starts stationary calibration");
    mock_imu.raw[3] = 500; /* 模拟按下 S5 的冲击 */
    sample_ms(100u, 0u);
    CHECK(imu->cal == SKY_IMU_CAL_BUSY && !imu->samples, "settle before collecting stationary samples");
    mock_imu.raw[3] = 16;
    sample_ms(1250u, 0u);
    CHECK(imu->cal == SKY_IMU_CAL_DONE && imu->acc_zero && imu->acc_mg[0] == 0 && imu->acc_mg[1] == 0 &&
          imu->acc_mg[2] == 1000 && strstr(uart_text, "imu_cal=DONE gyro_zero=1 acc_zero=1") &&
          strstr(uart_text, "acc_mg=0,0,1000 gyro_mdps=0,0,0 acc_bias_mg=10,-20,10 gyro_bias_mdps=976,-488,0 att_valid=1"),
          "single pose retains 1 g, one event per hold");
    CHECK(bench.attitude.valid && bench.attitude.yaw_ref == 2u &&
          strstr(uart_text, "yaw_ref=2 roll_deg=0.00 pitch_deg=0.00 yaw_deg=0.00"),
          "successful S5 establishes a level frame exactly once");
    mock_imu.raw[2] = 6185;
    sample_ms(5u, 0u);
    mock_imu.raw[2] = 4137;
    sample_ms(195u, 0u);
    CHECK(strstr(uart_text, "bump_mg=500 gps=") && !bench.attitude.vertical_mg,
          "UART retains a single IMU shock between reports");
    s5 = 0u;
    mock_imu.raw[5] = -1476;
    sample_ms(500u, 0u);
    mock_imu.raw[5] = 0;
    CHECK(bench.attitude.yaw_cdeg == 4500, "right turn is positive");
    sample_ms(200u, 0u);
    CHECK(strstr(uart_text, "yaw_deg=45.00 acc_w_pct="), "relative yaw reported in degrees");
    sample_ms(30u, 0u);
    s5 = 1u;
    sample_ms(380u, 0u);
    mock_imu.raw[0] = 310;
    sample_ms(20u, 0u);
    CHECK(imu->cal == SKY_IMU_CAL_REJECT && imu->acc_bias_mg[0] == 10 && imu->gyro_bias_mdps[0] == 976,
          "motion span invalidates partial window and preserves old zero");
    s5 = 0u;
    mock_imu.raw[0] = 4096;
    mock_imu.raw[2] = 0;
    sample_ms(30u, 0u);
    s5 = 1u;
    sample_ms(380u, 0u);
    CHECK(imu->cal == SKY_IMU_CAL_REJECT && imu->acc_bias_mg[2] == 10, "wrong gravity axis rejected");
    s5 = 0u;
    mock_imu.raw[0] = 41;
    mock_imu.raw[2] = 4137;
    sample_ms(30u, 0u);
    s5 = 1u;
    sample_ms(100u, 0u);
    CHECK(imu->cal == SKY_IMU_CAL_BUSY, "restart calibration after rejection");
    s5 = 0u;
    sample_ms(1u, 1u);
    CHECK(imu->cal == SKY_IMU_CAL_REJECT && !pwm_pm, "first S2 sample cancels calibration before debounce");
    sample_ms(29u, 1u); /* 消抖结束后还需等待下一次 10 ms 控制节拍 */
    CHECK(bench.app == SKY_APP_RUN && imu->cal == SKY_IMU_CAL_REJECT && imu->acc_zero,
          "S2 always wins over calibrating");
    CHECK(bench.attitude.valid && bench.attitude.yaw_ref == 2u && bench.attitude.yaw_cdeg == 4500,
          "S2 and rejected calibration keep the current reference");
    steering_keys = SKY_KEY_LEFT;
    speed_ms(150u, 2000u, 0u);
    s5 = 1u;
    speed_ms(120u, 2000u, 0u);
    CHECK(imu->cal == SKY_IMU_CAL_REJECT && imu->valid && steer_us == left_us &&
          bench.speed.mode == SKY_SPEED_PI && !bench.gate.fault, "PI and turn unaffected, S5 rejected in RUN");
    mock_imu.hang = 1u;
    steering_keys = SKY_KEY_RIGHT;
    speed_ms(120u, 2000u, 0u);
    CHECK(mock_imu.aborted && !imu->valid && imu->device.state == SKY_IMU_IO &&
          !bench.attitude.valid && steer_us == right_us && bench.speed.mode == SKY_SPEED_PI && !bench.missed_samples &&
          strstr(uart_text, "imu=IO imu_valid=0"), "SPI timeout releases CS, PI and steering continue");
    uart_room = 0u;
    speed_ms(40u, 2000u, 1u); /* 停车另留 10 ms 给原有的 1‰ 过渡 */
    CHECK(!pwm_pm && steer_us == SKY_SERVO_CENTER_US && bench.app == SKY_APP_STANDBY,
          "S2 stops with stalled IMU and blocked UART");
    uart_room = 12u;
    mock_imu.online = 0u;
}
#endif

static void test_imu_errors(void)
{
    mock_imu.online = 1u;
    boot(0u, 1u);
    mock_imu.id = 0xFFu;
    sample_ms(180u, 0u);
    CHECK(bench.imu.device.state == SKY_IMU_ID && !mock_imu.reset && !mock_imu.bytes &&
          strstr(uart_text, "imu=ID imu_valid=0"), "no writes to wrong device");
    boot(0u, 1u);
    mock_imu.init_status = 2u;
    sample_ms(700u, 0u);
    CHECK(bench.imu.device.state == SKY_IMU_CONFIG && !mock_imu.power, "reject nonzero init error");
    boot(0u, 1u);
    mock_imu.corrupt_readback = 1u;
    sample_ms(700u, 0u);
    CHECK(bench.imu.device.state == SKY_IMU_CONFIG && !bench.imu.valid, "wrong range readback");
    boot(0u, 1u);
    mock_imu.ready = 0u;
    sample_ms(700u, 0u);
    CHECK(bench.imu.device.state == SKY_IMU_STALE && !bench.imu.seq, "no first sample timeout");
    mock_imu.ready = 0xC0u;
    sample_ms(20u, 0u);
    mock_imu.id = 0u;
    sample_ms(30u, 0u);
    CHECK(!bench.imu.valid && bench.imu.device.state == SKY_IMU_IO && bench.imu.seq > 0,
          "disconnected MISO never supplies valid zeroes");
    boot(0u, 1u);
    sample_ms(40u, 0u);
    sample_ms(20u, 1u);
    speed_ms(540u, 2000u, 0u);
    CHECK(bench.speed.mode == SKY_SPEED_PI && pwm_pm && !bench.missed_samples &&
          bench.imu.valid && !bench.imu.samples, "PI runs throughout upload, no calibration while moving");
#if SKY_Z129_MODE == SKY_Z129_OFF
    s5 = 1u;
    speed_ms(30u, 2000u, 0u);
    CHECK(bench.imu.cal == SKY_IMU_CAL_REJECT && !bench.attitude.valid, "reject S5 in RUN before first zero");
    s5 = 0u;
#endif
    speed_ms(30u, 2000u, 1u);
    CHECK(!pwm_pm && !bench.gate.fault, "S2 stop after upload");
    sample_ms(1300u, 0u);
    CHECK(bench.imu.gyro_zero && !bench.imu.acc_zero && bench.attitude.valid &&
          bench.attitude.yaw_ref == 1u, "returning to standby permits first gyro alignment");
    mock_imu.online = 0u;
}
#endif

static void test_gps_bench(void)
{
    static const char stream[] =
        "$GNGGA,070000.50,3114.123456,N,12129.654321,E,1,12,0.9,20.0,M,0.0,M,,*76\r\n"
        "$GNRMC,070000.500,A,3114.123456,N,12129.654321,E,5.000,82.45,250626,,,A*77\r\n";
    mock_imu.online = 1u;
    boot(UINT32_MAX - 600000u, 1u);
    sample_ms(2100u, 0u);
    CHECK(bench.gps.state == SKY_GPS_WAIT && !bench.gps.fix.valid &&
          strstr(uart_text, "gps=WAIT gps_valid=0 lat_deg=NA lon_deg=NA sog_mps=NA cog_deg=NA cog_valid=0"),
          "independent UART waiting, no fabricated coordinates");
    gps_mock.stream = stream;
    sample_ms(200u, 0u);
    CHECK(bench.gps.seq == 1u && !bench.gps.io_errors && !bench.gps.bad_frames &&
          strstr(uart_text, "gps=OK gps_valid=1 lat_deg=31.2353909 lon_deg=121.4942387 sog_mps=2.572 "
                            "cog_deg=82.45 cog_valid=1 gps_sat=12 gps_age_ms=") &&
          strstr(uart_text, "gps_err=0 hdg="), "signed position, speed, true course and satellite count on UART");
#if SKY_IMU_ENABLED
    CHECK(bench.attitude.valid && bench.attitude.yaw_ref == 1u && !bench.attitude.yaw_cdeg,
          "true course never overwrites relative IMU yaw");
    CHECK(bench.heading.state == SKY_HEADING_ALIGN && !bench.heading.valid &&
          strstr(uart_text, "hdg=ALIGN heading_deg=NA heading_valid=0 hdg_age_ms=NA hdg_n=0 hctrl="),
          "single GPS epoch leaves north heading invalid");
    static const char second[] =
        "$GNRMC,070000.700,A,3114.123456,N,12129.654321,E,5.000,82.45,250626,,,A*75\r\n";
    gps_mock.stream = second;
    sample_ms(200u, 0u);
    CHECK(bench.heading.valid && bench.heading.heading_cdeg == 8245u && bench.heading.updates == 1u &&
          !bench.attitude.yaw_cdeg && strstr(uart_text, "hdg=FUSED heading_deg=82.45 heading_valid=1 hdg_age_ms=") &&
          strstr(uart_text, " hdg_n=1 hctrl=") && strstr(uart_text, " hreason=NONE\r\n"),
          "RMC-only update, true heading and complete serial record");
#if SKY_Z129_MODE == SKY_Z129_OFF
    s5 = 1u;
    sample_ms(30u, 0u);
    s5 = 0u;
    for (unsigned i = 0u; i < 13u; ++i)
    {
        gps_mock.stream = second;
        sample_ms(100u, 0u);
    }
    CHECK(bench.gps.seq == 2u && bench.gps.fix.valid && bench.imu.acc_zero &&
          bench.attitude.yaw_ref == 2u && bench.attitude.valid && !bench.missed_samples,
          "GPS traffic during S5 calibration, no repeated UTC refresh or missed samples");
    CHECK(!bench.heading.valid && bench.heading.state == SKY_HEADING_WAIT && !bench.heading.updates,
          "successful S5 drops north alignment and ignores duplicate RMC");
#endif
#else
    CHECK(bench.heading.state == SKY_HEADING_OFF && !bench.heading.valid &&
          strstr(uart_text, "hdg=OFF heading_deg=NA heading_valid=0"), "GPS only with IMU disabled");
#endif
    gps_mock.stream = "$GNRMC,070001.0,A,3114.123456,N,12129.654321,E,0.030,123.00,250626,,,A*4E\r\n";
    sample_ms(200u, 0u);
    CHECK(bench.gps.fix.valid && !bench.gps.fix.course_valid &&
          strstr(uart_text, "sog_mps=0.015 cog_deg=NA cog_valid=0"), "low-speed heading hidden, position valid");
    steering_keys = SKY_KEY_LEFT;
    sample_ms(20u, 1u);
    gps_mock.stream = "$GNRMC,070002.00,V,,,,,,,250626,,,N*63\r\n";
    speed_ms(200u, 2000u, 0u);
    CHECK(bench.gps.state == SKY_GPS_NOFIX && !bench.gps.fix.valid &&
          bench.speed.mode == SKY_SPEED_PI && steer_us == left_us && !bench.gate.fault &&
          strstr(uart_text, "gps=NOFIX gps_valid=0 lat_deg=NA lon_deg=NA sog_mps=NA cog_deg=NA"),
          "fix loss while steering and tracking motor speed");
    steering_keys = SKY_KEY_RIGHT;
    gps_mock.stream = "$GNRMC,111111.10,A,0000.000006,S,00000.061230,W,3.600,0.01,250626,,,A*7F\r\n";
    speed_ms(200u, 2000u, 0u);
    CHECK(strstr(uart_text, "lat_deg=-0.0000001 lon_deg=-0.0010205 sog_mps=1.852 cog_deg=0.01 cog_valid=1"),
          "small signed coordinates and fractional leading zeros");
#if SKY_IMU_ENABLED && SKY_Z129_MODE == SKY_Z129_OFF
    gps_mock.stream = "$GNRMC,111112.10,A,0000.000006,S,00000.061230,W,3.600,0.01,250626,,,A*7C\r\n";
    speed_ms(200u, 2000u, 0u);
    CHECK(bench.heading.valid && bench.heading.updates == 1u && bench.heading.heading_cdeg == 1u &&
          strstr(uart_text, "hdg=FUSED heading_deg=0.01 heading_valid=1"), "realign after S5 during PI");
    mock_imu.raw[5] = -16; /* 静止车身上注入约 1°/s 的陀螺残余偏差 */
    speed_ms(800u, 2000u, 0u);
    mock_imu.raw[5] = 0;
    gps_mock.stream = "$GNRMC,111113.10,A,0000.000006,S,00000.061230,W,3.600,0.01,250626,,,A*7D\r\n";
    speed_ms(200u, 2000u, 0u);
    CHECK(bench.heading.updates == 2u && bench.attitude.yaw_cdeg > 70 &&
          bench.heading.heading_cdeg > 50u && bench.heading.heading_cdeg < bench.attitude.yaw_cdeg &&
          bench.speed.mode == SKY_SPEED_PI && steer_us == right_us && !bench.gate.fault,
          "GPS corrects drift while PI and S4 remain active");
#endif
    uart_room = 0u;
    gps_mock.fail = 1u;
    speed_ms(50u, 2000u, 0u);
    CHECK(bench.gps.state == SKY_GPS_IO && !bench.gps.fix.valid && bench.speed.mode == SKY_SPEED_PI &&
          steer_us == right_us && !bench.missed_samples, "GPS RX and debug TX faults isolated from control");
#if SKY_IMU_ENABLED && SKY_Z129_MODE == SKY_Z129_OFF
    CHECK(bench.heading.valid && bench.heading.state == SKY_HEADING_COAST, "IMU bridges GPS UART loss");
#endif
    speed_ms(40u, 2000u, 1u);
    CHECK(!pwm_pm && bench.app == SKY_APP_STANDBY && steer_us == SKY_SERVO_CENTER_US,
          "second S2 still stops with both UARTs unavailable");
    uart_room = 12u;
    mock_imu.online = 0u;
    gps_mock.ready = 0u;
    boot(0u, 1u);
    sample_ms(20u, 0u);
    sample_ms(20u, 1u);
    speed_ms(160u, 2000u, 0u);
    CHECK(bench.gps.state == SKY_GPS_OFF && bench.speed.mode == SKY_SPEED_PI && !bench.gate.fault,
          "GPS init failure does not disable manual driving");
    gps_mock.ready = 1u;
}

#if SKY_IMU_ENABLED
static sky_ground_observation_t camera;

static void trial_frame(uint8_t view)
{
    camera.view = view;
    camera.t_capture_us = now_us;
    ++camera.seq;
    sky_ground_observation_publish(&camera);
}

static void trial_ticks(uint8_t view, unsigned ticks)
{
    for (unsigned i = 0; i < ticks; ++i)
    {
        trial_frame(view);
        if (i % 10u == 0u) { display_ack(); }
        if (bench.menu.trial.mode == TRIAL_STEER) { ui_key(0, 10); }
        else { speed_ms(10, 1100u, 0u); }
    }
}

static void trial_boot(uint8_t mode, uint16_t seconds)
{
    memset(&g_sky_shared, 0, sizeof(g_sky_shared));
    mock_imu.online = 1u;
    boot(UINT32_MAX - 2600000u, 1u);
    sky_menu_enable(&bench);
    bench.ground_config = (sky_ground_run_config_t){ 1800, 1100, 215, 450, 550, 300 };
    worker.out.page = worker.menu.page = UI_AUTO_TEST;
    worker.out.trial = worker.menu.trial = (sky_trial_config_t){
        .mode = mode, .seconds = seconds, .max_rpm = 1500u };
    ui_key(0, 2100);
    CHECK(bench.trial.block == TRIAL_VISION && !pwm_pm, "real frames required with valid calibration");
    CHECK(!bench.trial.vision_ok && bench.trial.vision_issue == TRIAL_OBS_NONE,
          "before the first observation the display reports no data");
    camera = (sky_ground_observation_t){ .quality = 90u, .valid = 1u, .path_x_mm = 900,
        .path_y_mm = 160, .entry_mm = 900, .gap_count = 2, .gap_target = 1,
        .gap_width_mm = 650, .gap_x_mm = 600, .gap_y_mm = -200 };
    trial_frame(SKY_VIEW_PATH);
    ui_key(0, 10);
    CHECK(bench.trial.block == TRIAL_READY && bench.trial.vision_ok, "IMU and new path permit a trial");
}

static void trial_start(uint8_t mode, uint16_t seconds)
{
    trial_boot(mode, seconds);
    display_ack();
    tap(1);
    CHECK(bench.app == SKY_APP_RUN && bench.trial.active, "explicit start on auto test");
}

static void test_trial_menu(void)
{
    boot(0, 1);
    sky_menu_enable(&bench);
    tap(8); tap(1); tap(1); tap(4);
    CHECK(bench.menu.page == UI_AUTO_TEST && bench.trial.block == TRIAL_PASSIVE, "passive boot");
    display_ack(); tap(1);
    CHECK(!writes && !steer_writes && bench.app == SKY_APP_STANDBY, "passive page cannot actuate");
    tap(8); tap(1); tap(4);
    CHECK(bench.menu.page == UI_AUTO_SETUP, "enter auto setup");
    tap(1); tap(1); tap(4);
    for (unsigned i = 0; i < 4; ++i) { tap(1); }
    CHECK(bench.menu.trial.max_rpm == 1800, "upper trip limit");
    for (unsigned i = 0; i < 7; ++i) { tap(2); }
    CHECK(bench.menu.trial.max_rpm == 1200, "lower trip limit");
    tap(4);
    for (unsigned i = 0; i < 5; ++i) { tap(2); }
    CHECK(bench.menu.trial.mode == TRIAL_TRACK && bench.menu.trial.seconds == 1 && !writes,
          "mode and deadline setup do not drive");
    tap(8); tap(2); tap(4); display_ack(); tap(1);
    CHECK(bench.trial.block == TRIAL_CAL && !writes, "factory zero calibration prevents start");
    tap(8); tap(1); tap(1); tap(4); tap(1); tap(2);
    CHECK(bench.menu.page == UI_VISION && !writes && !steer_writes, "vision page remains passive");
}

static void test_trials(void)
{
    puts("== P1.0 autonomous trials / launch interlock / deadlines ==");
    trial_boot(TRIAL_TRACK, 5);
    sky_panel_data_t panel;
    camera.quality = 69u;
    trial_frame(SKY_VIEW_PATH);
    ui_key(0, 60);
    CHECK(sky_panel_get(&panel) && panel.page == UI_AUTO_TEST && !panel.vision_ok &&
          panel.vision_issue == TRIAL_OBS_INVALID && panel.block == TRIAL_VISION && !writes,
          "low quality observation is rejected and reported through CPU2");
    ui_key(0, 60);
    CHECK(sky_panel_get(&panel) && !panel.vision_ok && panel.vision_issue == TRIAL_OBS_EXPIRED &&
          panel.block == TRIAL_VISION && !writes, "expired observation remains locked");
    camera.quality = 90u;
    trial_frame(SKY_VIEW_PATH);
    ui_key(0, 60);
    CHECK(sky_panel_get(&panel) && panel.vision_ok && panel.vision_issue == TRIAL_OBS_NONE &&
          panel.block == TRIAL_READY && !writes, "valid observation clears warning without starting");

    trial_boot(TRIAL_TRACK, 5);
    sky_panel_stamp_t wrong = { .page = UI_AUTO_TEST, .generation = bench.menu.generation,
        .time_us = now_us, .trial = bench.menu.trial, .trial_ready = 1u };
    ++wrong.trial.seconds;
    sky_panel_confirm(&wrong);
    tap(1);
    CHECK(!writes && bench.app == SKY_APP_STANDBY, "wrong displayed deadline cannot authorize");
    trial_frame(SKY_VIEW_PATH);
    wrong.trial = bench.menu.trial;
    wrong.trial_ready = 0;
    sky_panel_confirm(&wrong);
    tap(1);
    CHECK(!writes, "locked display cannot authorize start");

    trial_start(TRIAL_TRACK, 5);
    sky_ground_observation_publish(&camera);
    ui_key(0, 10);
    CHECK(!pwm_pm && bench.trial.result == TRIAL_VISION && bench.trial.vision_issue == TRIAL_OBS_INVALID,
          "replayed exposure trips tracking");

    trial_start(TRIAL_TRACK, 5);
    trial_frame(SKY_VIEW_PATH);
    sample_ms(90, 0);
    CHECK(!pwm_pm && bench.trial.result == TRIAL_VISION && bench.trial.vision_issue == TRIAL_OBS_EXPIRED,
          "camera stopped on a good image");

    trial_start(TRIAL_TRACK, 5);
    mock_imu.hang = 1u;
    trial_ticks(SKY_VIEW_PATH, 8);
    CHECK(!pwm_pm && bench.trial.result == TRIAL_IMU, "IMU loss faults autonomous tracking");
    mock_imu.hang = 0u;

    trial_start(TRIAL_STEER, 2);
    trial_ticks(SKY_VIEW_PATH, 85);
    CHECK((SKY_SERVO_REVERSED ? steer_us < SKY_SERVO_CENTER_US : steer_us > SKY_SERVO_CENTER_US) &&
          !writes && !bench.gate.cmd.drive_value &&
          bench.speed.mode == SKY_SPEED_OFF, "steer-only never starts PI or motor");
    ui_key(4, 20);
    CHECK(bench.trial.result == TRIAL_KEY && !writes && steer_us == SKY_SERVO_CENTER_US,
          "key stops steer-only and recenters");

    trial_start(TRIAL_TRACK, 1);
    uint32_t start = bench.trial.start_us;
    CHECK(pwm_pm && bench.speed.target_rpm == 1100u, "low-speed tracking active");
    trial_ticks(SKY_VIEW_PATH, 98);
    CHECK(bench.trial.active && now_us - start == 990000u, "still running just before deadline");
    trial_ticks(SKY_VIEW_PATH, 2);
    CHECK(now_us < start && bench.app == SKY_APP_STANDBY && !pwm_pm &&
          bench.trial.result == TRIAL_TIME && !bench.speed.request_pm, "auto deadline across wrap");

    trial_start(TRIAL_FULL, 20);
    CHECK(bench.speed.target_rpm == 1400u, "cruise leaves 100 rpm margin");
    speed_ms(2, 1550u, 0);
    CHECK(bench.app == SKY_APP_FAULT && bench.trial.result == TRIAL_FAST &&
          !pwm_pm && !bench.trial.active, "sample-level overspeed trip");
    display_ack(); tap(1);
    CHECK(bench.app == SKY_APP_STANDBY && !pwm_pm, "fault acknowledgment cannot restart");

    trial_start(TRIAL_TRACK, 20);
    worker.menu.trial.seconds = 25;
    trial_ticks(SKY_VIEW_PATH, 3);
    CHECK(bench.app == SKY_APP_FAULT && bench.trial.result == TRIAL_LINK && !pwm_pm,
          "cannot extend live trial");

    trial_start(TRIAL_TRACK, 5);
    for (unsigned i = 0; i < 50; ++i) { trial_frame(SKY_VIEW_PATH); speed_ms(10, 1100, 0); }
    CHECK(bench.trial.result == TRIAL_LINK && !pwm_pm, "display stall aborts auto");

    trial_start(TRIAL_ELEMENT, 30);
    trial_ticks(SKY_VIEW_APPROACH, 1);
    trial_ticks(SKY_VIEW_TERRAIN, 3);
    trial_ticks(SKY_VIEW_EXIT, 2);
    CHECK(bench.trial.active, "do not count two exit images");
    trial_ticks(SKY_VIEW_EXIT, 2);
    CHECK(bench.app == SKY_APP_FINISHED && bench.trial.result == TRIAL_COMPLETE && !pwm_pm,
          "single element stops without exiting into cruise");

    trial_start(TRIAL_CONES, 30);
    trial_ticks(SKY_VIEW_APPROACH, 1);
    trial_ticks(SKY_VIEW_TERRAIN, 1);
    CHECK(bench.trial.result == TRIAL_ORDER && !pwm_pm, "cones rejects a different element");
    trial_start(TRIAL_CONES, 30);
    trial_ticks(SKY_VIEW_APPROACH, 1);
    trial_ticks(SKY_VIEW_CONES, 3);
    camera.gap_passed = 1; camera.gap_side = -1; camera.gap_target = 2;
    trial_ticks(SKY_VIEW_CONES, 1);
    camera.gap_passed = 2; camera.gap_side = 1;
    trial_ticks(SKY_VIEW_CONES, 1);
    trial_ticks(SKY_VIEW_EXIT, 4);
    CHECK(bench.app == SKY_APP_FINISHED && bench.ground_run.passed == 2 && !pwm_pm,
          "confirmed gaps and exit finish cones");

    trial_start(TRIAL_CONES, 30);
    trial_ticks(SKY_VIEW_APPROACH, 1);
    trial_ticks(SKY_VIEW_CONES, 10);
    camera.gap_passed = 1; camera.gap_side = -1; camera.gap_target = 2;
    trial_ticks(SKY_VIEW_CONES, 2);
    CHECK(bench.trial.active && pwm_pm && steer_us != SKY_SERVO_CENTER_US,
          "consistent crossing keeps tracking the second gap");
    camera.gap_side = 1;
    trial_ticks(SKY_VIEW_CONES, 1);
    CHECK(bench.trial.result == TRIAL_GAP && !bench.trial.active && !pwm_pm &&
          steer_us == SKY_SERVO_CENTER_US && bench.ground_run.passed == 1u,
          "contradictory crossing stops drive and centers steering");

    trial_start(TRIAL_BYPASS, 30);
    trial_ticks(SKY_VIEW_BYPASS, 3);
    trial_ticks(SKY_VIEW_BYPASS_EXIT, 4);
    CHECK(bench.app == SKY_APP_FINISHED && !pwm_pm, "isolated bypass exits before barrel");
    trial_start(TRIAL_TURN, 30);
    trial_ticks(SKY_VIEW_BARREL, 3);
    trial_ticks(SKY_VIEW_RETURN_PATH, 3);
    CHECK(bench.trial.active, "camera alone cannot finish turn");
    bench.ground_run.turn_yaw_cdeg = 17500;
    trial_ticks(SKY_VIEW_RETURN_PATH, 2);
    CHECK(bench.app == SKY_APP_FINISHED && !pwm_pm, "turn also requires reversed heading");

    trial_start(TRIAL_TURN, 30);
    trial_ticks(SKY_VIEW_BARREL, 3);
    bench.trial.turn_us = now_us - 9990000u;
    trial_ticks(SKY_VIEW_BARREL, 1);
    CHECK(bench.trial.result == TRIAL_TURN_TIMEOUT && !pwm_pm, "turn deadline");
    trial_start(TRIAL_ELEMENT, 30);
    trial_ticks(SKY_VIEW_APPROACH, 1);
    bench.trial.area_us = now_us - 14990000u;
    trial_ticks(SKY_VIEW_APPROACH, 1);
    CHECK(bench.trial.result == TRIAL_AREA_TIMEOUT && !pwm_pm, "area deadline");
    trial_start(TRIAL_CONES, 30);
    trial_ticks(SKY_VIEW_APPROACH, 1);
    trial_ticks(SKY_VIEW_CONES, 403);
    CHECK(bench.trial.result == TRIAL_GAP_TIMEOUT && !pwm_pm, "unchanged gap cannot renew timeout");
    mock_imu.online = 0;
}

static void test_wingless_control(void)
{
    const sky_ground_run_config_t ground = { 1800, 900, 215, 450, 550, 300 };
    mock_imu.online = 1u;
    boot(0u, 1u);
    sky_bench_enable_ground_run(&bench, &ground);
    sample_ms(2100u, 0u);
    sample_ms(30u, 1u);
    CHECK(bench.app == SKY_APP_STANDBY && !pwm_pm, "no live visual observation prevents start");
    sample_ms(30u, 0u);
    sky_ground_observation_t obs = { .seq = 1u, .t_capture_us = now_us, .valid = 1u,
        .quality = 90u, .view = SKY_VIEW_PATH, .path_x_mm = 1000, .path_y_mm = 240 };
    sky_ground_observation_publish(&obs);
    sample_ms(30u, 1u);
    CHECK(bench.app == SKY_APP_RUN && pwm_pm &&
          (SKY_SERVO_REVERSED ? steer_us < SKY_SERVO_CENTER_US : steer_us > SKY_SERVO_CENTER_US),
          "S2 and fresh perception drive through the real PWM and steering adapters");
    ++obs.seq;
    obs.t_capture_us = now_us;
    obs.view = SKY_VIEW_APPROACH;
    obs.entry_mm = 700u;
    sky_ground_observation_publish(&obs);
    speed_ms(30u, 1000u, 0u);
    CHECK(bench.speed.target_rpm == ground.crawl_rpm, "approach reaches the real speed controller");
    speed_ms(70u, 1000u, 0u);
    CHECK(bench.app == SKY_APP_FAULT && bench.gate.fault == SKY_FAULT_GROUND_OBSERVATION &&
          !pwm_pm && steer_us == SKY_SERVO_CENTER_US, "camera timeout drops PWM and centers steering");
    mock_imu.online = 0u;
}

static void test_heading_control_bench(void)
{
    mock_imu.online = 1u;
    boot(UINT32_MAX - 2600000u, 1u);
    sky_heading_ctrl_t *c = &bench.heading_ctrl;
    CHECK(c->enabled == SKY_HCTRL_ENABLED && c->state == SKY_HCTRL_OFF, "safe heading boot");
    c->enabled = 1u;
    c->mode = SKY_HCTRL_HOLD_CURRENT;
    sky_heading_ctrl_reset(c);
    sample_ms(2100u, 0u);
    sample_ms(20u, 1u);
    speed_ms(100u, 2000u, 0u);
    CHECK(bench.speed.mode == SKY_SPEED_PI && c->state == SKY_HCTRL_WAIT &&
          steer_us == SKY_SERVO_CENTER_US, "speed PI can run before GPS alignment");
    gps_mock.stream = "$GNRMC,070000.500,A,3114.123456,N,12129.654321,E,5.000,82.45,250626,,,A*77\r\n";
    speed_ms(200u, 2000u, 0u);
    CHECK(!c->target_valid && bench.heading.state == SKY_HEADING_ALIGN, "first fix cannot steer");
    gps_mock.stream = "$GNRMC,070000.700,A,3114.123456,N,12129.654321,E,5.000,82.45,250626,,,A*75\r\n";
    speed_ms(200u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO && c->target_cdeg == 8245u && steer_us == SKY_SERVO_CENTER_US &&
          strstr(uart_text, "hctrl=AUTO hmode=HOLD target_heading_deg=82.45 heading_err_deg=0.00"),
          "lock fused north heading and report target across timer wrap");
    mock_imu.raw[5] = -328; /* 模拟右转约 5°，GPS 暂停修正 */
    speed_ms(250u, 2000u, 0u);
    CHECK(bench.heading.state == SKY_HEADING_COAST && c->state == SKY_HCTRL_AUTO &&
          c->error_cdeg < -450 && c->d_pm < 0 && c->request_pm < 0 && c->request_pm >= -300 &&
          steer_us == sky_servo_target_us(c->request_pm) && bench.speed.mode == SKY_SPEED_PI,
          "IMU yaw disturbance drives limited left correction through gate and PWM");
    mock_imu.raw[5] = 0;
    speed_ms(80u, 2000u, 0u);
    uint32_t published = bench.gate.cmd.t_publish_us;
    steering_keys = SKY_KEY_LEFT;
    speed_ms(1u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_MANUAL && !c->request_pm && steer_us == SKY_SERVO_CENTER_US &&
          bench.gate.cmd.t_publish_us == published, "raw manual key revokes auto without renewing drive command");
    speed_ms(19u, 2000u, 0u);
    CHECK(steer_us == left_us, "debounced S3 overrides PD");
    steering_keys = SKY_KEY_LEFT | SKY_KEY_RIGHT;
    speed_ms(10u, 2000u, 0u);
    CHECK(steer_us == SKY_SERVO_CENTER_US && c->state == SKY_HCTRL_MANUAL, "both keys inhibit PD");
    steering_keys = 0u;
    speed_ms(250u, 2000u, 0u);
    gps_mock.stream = "$GNRMC,070001.500,A,3114.123456,N,12129.654321,E,5.000,87.45,250626,,,A*73\r\n";
    speed_ms(250u, 2000u, 0u);
    CHECK(!c->target_valid && c->reason == SKY_HCTRL_RELEASE && steer_us == SKY_SERVO_CENTER_US,
          "no old heading during manual release delay");
    speed_ms(10u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO && c->target_cdeg == bench.heading.heading_cdeg &&
          c->target_cdeg > 8700u && !c->request_pm, "HOLD relocks the new direction");
    sky_heading_ctrl_set_target(c, 9245);
    speed_ms(150u, 2000u, 0u);
    CHECK(c->request_pm > 60 && steer_us == sky_servo_target_us(c->request_pm) &&
          strstr(uart_text, "steer_src=AUTO heading_clip=0 hreason=NONE\r\n"), "right correction, complete UART");
    gps_mock.fail = 1u;
    speed_ms(100u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO && bench.heading.state == SKY_HEADING_COAST,
          "short GPS outage uses IMU when already active");
    speed_ms(2100u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_INVALID && c->reason == SKY_HCTRL_COAST_TIMEOUT &&
          bench.heading.valid && steer_us == SKY_SERVO_CENTER_US && bench.speed.mode == SKY_SPEED_PI,
          "2.5 s control limit is independent of 15 s display limit");
    gps_mock.stream = "$GNRMC,070004.500,A,3114.123456,N,12129.654321,E,5.000,87.45,250626,,,A*76\r\n";
    speed_ms(150u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO && c->request_pm > 0 && c->target_cdeg == 9245u,
          "GPS recovery retains fixed target");
    steering_keys = SKY_KEY_RIGHT;
    speed_ms(20u, 2000u, 0u);
    CHECK(steer_us == right_us && c->state == SKY_HCTRL_MANUAL, "S4 takes full manual authority");
    steering_keys = 0u;
    speed_ms(560u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO && c->target_cdeg == 9245u && c->request_pm > 0,
          "FIXED resumes after S4 release");
    /* 独立闭环不会因大偏差结束 RUN，可稳定观察控制器的退出原因。 */
    sky_heading_ctrl_set_target(c, 17245);
    speed_ms(200u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_INVALID && !c->request_pm && strstr(uart_text, "hreason=LARGE_ERROR"),
          "control record reports the large error");
    sky_heading_ctrl_set_target(c, 9245);
    speed_ms(50u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO, "corrected fixed target recovers the standalone controller");
    uart_room = 0u;
    speed_ms(20u, 2000u, 1u);
    CHECK(bench.app == SKY_APP_STANDBY && c->state == SKY_HCTRL_OFF && !c->request_pm &&
          steer_us == SKY_SERVO_CENTER_US && bench.motor.state == SKY_BLDC_STOPPING,
          "S2 cancels active PD with UART blocked");
    uart_room = 12u;
    speed_ms(30u, 2000u, 0u);
    speed_ms(30u, 2000u, 1u);
    speed_ms(60u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO && c->request_pm > 0, "fresh FUSED and PI permit restart");
    mock_imu.hang = 1u;
    speed_ms(40u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_INVALID && c->reason == SKY_HCTRL_IMU_LOST && !c->request_pm &&
          steer_us == SKY_SERVO_CENTER_US && bench.speed.mode == SKY_SPEED_PI && !bench.missed_samples,
          "IMU failure cancels auto steering without disturbing speed PI");
    mock_imu.online = 0u;
}

/* 以基准定位为原点的局部坐标，单位 m。经纬度按 1e-7 度的整数表示。 */
#define GEO_MM_PER_UNIT 11.119492664455873
static int32_t lat_of(double north_m)
{
    return 312353909 + (int32_t)llround(north_m * 1000.0 / GEO_MM_PER_UNIT);
}
static int32_t lon_of(double east_m)
{
    return 1214942387 + (int32_t)llround(east_m * 1000.0 /
                                        (GEO_MM_PER_UNIT * cos(31.2353909 * 0.0174532925199433)));
}

/* 目标位于基准点沿方位角 bearing_deg、距离 distance_m 处。 */
static void wp_target(double bearing_deg, double distance_m)
{
    CHECK(sky_waypoint_set_target(&bench.waypoint,
          lat_of(distance_m * cos(bearing_deg * 0.0174532925199433)),
          lon_of(distance_m * sin(bearing_deg * 0.0174532925199433))), "accept bench waypoint");
}

/* 生成一帧 RMC，经模拟 GPS 串口按 500 µs 轮询送入。定位为相对基准点的东北偏移，运动航向 82.45°。 */
static void feed_fix(double north_m, double east_m, uint32_t rpm, uint8_t pressed)
{
    static uint32_t utc_ms = 25200000u;  /* 07:00:00.000，每帧推进 1 s */
    static char sentence[112];
    double lat = lat_of(north_m) * 1e-7, lon = lon_of(east_m) * 1e-7;
    int lat_deg = (int)lat, lon_deg = (int)lon;
    utc_ms += 1000u;
    int n = snprintf(sentence, sizeof(sentence),
                     "$GNRMC,%02u%02u%02u.%03u,A,%02d%09.6f,N,%03d%09.6f,E,5.000,82.45,250626,,,A*",
                     (unsigned)(utc_ms / 3600000u), (unsigned)(utc_ms / 60000u % 60u),
                     (unsigned)(utc_ms / 1000u % 60u), (unsigned)(utc_ms % 1000u),
                     lat_deg, (lat - lat_deg) * 60.0, lon_deg, (lon - lon_deg) * 60.0);
    uint8_t crc = 0u;
    for (const char *p = sentence + 1; *p != '*'; ++p) { crc ^= (uint8_t)*p; }
    snprintf(sentence + n, sizeof(sentence) - (size_t)n, "%02X\r\n", crc);
    gps_mock.stream = sentence;
    /* 每帧独占一个 100 ms 解算周期，再给串口接收及控制节拍留出余量。 */
    if (rpm) { speed_ms(120u, rpm, pressed); } else { sample_ms(120u, pressed); }
}

static void test_waypoint_bench(void)
{
    sky_waypoint_t *wp = &bench.waypoint;
    sky_heading_ctrl_t *c = &bench.heading_ctrl;
    mock_imu.online = 1u;
    boot(UINT32_MAX - 2600000u, 1u);
    CHECK(wp->state == SKY_WP_OFF && wp->ready && wp->auto_allowed && !wp->stop_request,
          "navigation disabled at boot leaves S2 and heading control as configured");
    sample_ms(1000u, 0u);
    CHECK(strstr(uart_text, "NAV t_us=") && strstr(uart_text, " nav=OFF nav_en=0 nav_valid=0 ") &&
          strstr(uart_text, " nav_reason=DISABLED "), "idle UART reports navigation disabled");
    wp->enabled = 1u;
    sample_ms(1100u, 0u);
    CHECK(c->enabled && wp->state == SKY_WP_WAIT_TARGET, "runtime navigation owns the heading controller");
    sample_ms(20u, 1u);
    sample_ms(20u, 0u);
    CHECK(bench.app == SKY_APP_STANDBY && !writes && wp->state == SKY_WP_WAIT_TARGET && !wp->ready,
          "S2 cannot start without a target");
    CHECK(strstr(uart_text, " nav=WAIT_TARGET nav_en=1 nav_valid=0 wp_lat=NA wp_lon=NA dist_m=NA") &&
          strstr(uart_text, SKY_GPS_RX == SKY_GPS_P10_6 ? " nav_reason=NO_TARGET gps_rx=P10.6" :
                                                        " nav_reason=NO_TARGET gps_rx=P15.7"),
          "NAV record explains the blocked start");

    wp_target(82.45, 50.0);
    feed_fix(0.0, 0.0, 0u, 0u);
    CHECK(wp->state == SKY_WP_READY && wp->ready && bench.heading.state == SKY_HEADING_ALIGN,
          "valid fix makes the waypoint ready before any heading exists");
    sample_ms(20u, 1u);
    sample_ms(20u, 0u);
    speed_ms(100u, 2000u, 0u);
    CHECK(bench.app == SKY_APP_RUN && wp->state == SKY_WP_WAIT_HEADING && wp->auto_allowed &&
          bench.speed.mode == SKY_SPEED_PI && steer_us == SKY_SERVO_CENTER_US && c->state == SKY_HCTRL_WAIT,
          "start phase drives straight with the servo centered");
    feed_fix(0.33, 2.48, 2000u, 0u);
    speed_ms(350u, 2000u, 0u);
    CHECK(bench.heading.state == SKY_HEADING_FUSED && c->state == SKY_HCTRL_AUTO &&
          wp->state == SKY_WP_NAVIGATING && wp->reason == SKY_WP_REASON_NONE && !wp->stop_request,
          "navigation starts once the fused heading is established");
    CHECK(abs((int)c->target_cdeg - (int)wp->geo.bearing_cdeg) <= 1 &&
          abs((int)wp->geo.bearing_cdeg - 8245) <= 10, "waypoint bearing is the heading target");
    CHECK(strstr(uart_text, "nav=NAVIGATING nav_en=1 nav_valid=1 wp_lat=") &&
          strstr(uart_text, " bearing_deg=82.") && strstr(uart_text, " nav_reason=NONE gps_rx=") &&
          strstr(uart_text, "hmode=FIXED target_heading_deg=82."), "NAV and control records report navigation");

    mock_imu.raw[5] = -328; /* 车头向右偏约 5°，GPS 暂停修正 */
    speed_ms(130u, 2000u, 0u);
    feed_fix(0.46, 3.45, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO && c->request_pm < 0 && c->request_pm >= -300 &&
          steer_us == sky_servo_target_us(c->request_pm) && wp->state == SKY_WP_NAVIGATING &&
          bench.speed.mode == SKY_SPEED_PI, "heading PD steers back toward the waypoint while the speed PI runs");
    mock_imu.raw[5] = 0;
    speed_ms(80u, 2000u, 0u);

    steering_keys = SKY_KEY_LEFT;
    uint32_t manual_log = uart_len;
    speed_ms(30u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_MANUAL && steer_us == left_us && wp->state == SKY_WP_NAVIGATING &&
          wp->reason == SKY_WP_REASON_MANUAL && wp->auto_allowed, "S3 takes over and keeps the waypoint");
    speed_ms(500u, 2000u, 0u); /* 允许正在发送的主记录及手动接管记录先排空。 */
    CHECK(strstr(uart_text + manual_log, "nav=NAVIGATING") && strstr(uart_text + manual_log, "nav_reason=MANUAL"),
          "NAV record reports the manual override");
    steering_keys = 0u;
    speed_ms(500u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_WAIT && c->reason == SKY_HCTRL_RELEASE && !c->request_pm,
          "manual release holds automatic steering for 500 ms");
    speed_ms(20u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_WAIT && !c->request_pm && wp->reason == SKY_WP_REASON_WAIT_HEADING,
          "coasting alone cannot resume automatic steering");
    feed_fix(0.67, 5.0, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO && wp->reason == SKY_WP_REASON_NONE,
          "navigation resumes after the release delay");

    uint32_t solved = wp->solutions;
    feed_fix(3.0, 20.0, 2000u, 0u);
    CHECK(wp->solutions == solved + 1u && c->target_cdeg == wp->geo.bearing_cdeg,
          "each new fix updates the heading target once");

    feed_fix(5.8, 43.7, 2000u, 0u);  /* 距目标约 6 m */
    CHECK(wp->state == SKY_WP_NAVIGATING, "still navigating outside the arrival radius");
    feed_fix(6.3, 47.6, 2000u, 0u);  /* 距目标约 2 m */
    CHECK(wp->state == SKY_WP_ARRIVE_CHECK && wp->stop_request && wp->arrive_count == 1u &&
          bench.app == SKY_APP_STANDBY && steer_us == SKY_SERVO_CENTER_US && c->state == SKY_HCTRL_OFF,
          "the first fix inside the radius requests the stop and centers the steering");
    speed_ms(50u, 2000u, 0u);
    CHECK(!pwm_pm && bench.app == SKY_APP_STANDBY, "drive removed after the navigation stop");
    feed_fix(6.4, 48.1, 0u, 0u);
    feed_fix(6.3, 47.7, 0u, 0u);
    CHECK(wp->state == SKY_WP_ARRIVED && wp->arrived && wp->arrive_count == SKY_WP_CONFIRM_COUNT,
          "three independent fixes confirm arrival");
    sample_ms(200u, 0u);
    CHECK(strstr(uart_text, " nav=ARRIVED nav_en=1") && strstr(uart_text, "arrive_count=3 arrived=1") &&
          strstr(uart_text, " nav_reason=ARRIVED "), "NAV record reports the arrival");
    feed_fix(1.0, 7.5, 0u, 0u);  /* 定位漂移到 10 m 外 */
    sample_ms(200u, 0u);
    CHECK(wp->state == SKY_WP_ARRIVED && bench.app == SKY_APP_STANDBY && !pwm_pm,
          "drift after arrival never restarts the drive");
    sample_ms(20u, 1u);
    sample_ms(30u, 0u);
    CHECK(bench.app == SKY_APP_STANDBY && wp->state != SKY_WP_ARRIVED && !pwm_pm,
          "S2 acknowledges the arrival without starting");

    wp_target(82.45, 60.0);
    sample_ms(110u, 0u);
    CHECK(wp->state == SKY_WP_READY && wp->ready, "new target rearms navigation");
    sample_ms(20u, 1u);
    sample_ms(20u, 0u);
    speed_ms(100u, 2000u, 0u);
    CHECK(bench.app == SKY_APP_RUN && wp->state == SKY_WP_NAVIGATING && c->state == SKY_HCTRL_AUTO,
          "restart with the new target and a current fused heading");
    speed_ms(20u, 2000u, 1u);
    speed_ms(60u, 2000u, 0u);
    CHECK(bench.app == SKY_APP_STANDBY && !pwm_pm && wp->state == SKY_WP_READY && !wp->stop_request,
          "S2 stop ends the run and returns to ready");

    wp_target(172.45, 50.0);  /* 目标偏离当前运动航向 90° */
    sample_ms(110u, 0u);
    sample_ms(20u, 1u);
    sample_ms(20u, 0u);
    /* 导航停车后控制器立即复位。逐拍捕获真实原因，串口另查导航锁存。 */
    uint8_t large_error = 0u;
    for (unsigned i = 0u; i < 100u; ++i)
    {
        speed_ms(1u, 2000u, 0u);
        large_error |= c->state == SKY_HCTRL_INVALID && c->reason == SKY_HCTRL_LARGE_ERROR;
    }
    CHECK(large_error, "heading controller rejects the waypoint before the navigation stop");
    feed_fix(0.0, 0.0, 2000u, 0u);
    speed_ms(200u, 2000u, 0u);
    CHECK(wp->state == SKY_WP_INVALID && wp->reason == SKY_WP_REASON_LARGE_ERROR &&
          bench.app == SKY_APP_STANDBY && steer_us == SKY_SERVO_CENTER_US && !c->request_pm,
          "a target beyond 45 deg stops navigation instead of turning around");
    feed_fix(0.0, 0.0, 0u, 0u);
    feed_fix(0.0, 0.0, 0u, 0u);
    sample_ms(200u, 0u);
    CHECK(wp->state == SKY_WP_INVALID && bench.app == SKY_APP_STANDBY && !pwm_pm,
          "continued fixes cannot restart a stopped large-error run");
    CHECK(strstr(uart_text, "nav=INVALID") && strstr(uart_text, "nav_reason=LARGE_ERROR"),
          "NAV record retains the large error after the controller resets");

    sample_ms(20u, 1u);
    sample_ms(30u, 0u);  /* S2 确认失效 */
    CHECK(bench.app == SKY_APP_STANDBY && wp->state == SKY_WP_READY && wp->ready,
          "S2 acknowledges the failure without starting");
    sample_ms(20u, 1u);
    sample_ms(20u, 0u);
    speed_ms(100u, 2000u, 0u);
    feed_fix(0.0, 0.0, 2000u, 0u);
    speed_ms(200u, 2000u, 0u);
    CHECK(wp->state == SKY_WP_INVALID && wp->reason == SKY_WP_REASON_LARGE_ERROR &&
          bench.app == SKY_APP_STANDBY && !pwm_pm,
          "re-authorization does not bypass the large-error protection");

    /* 目标改回运动航向方向，S5 标定后融合航向重新建立，导航随之恢复。 */
    wp_target(82.45, 50.0);
    CHECK(wp->state == SKY_WP_INVALID && !wp->ready, "a replacement cannot acknowledge an invalid run");
    sample_ms(20u, 1u);
    sample_ms(110u, 0u); /* 确认后重新解算也受 100 ms 周期限制。 */
    CHECK(wp->state == SKY_WP_READY && bench.app == SKY_APP_STANDBY && !pwm_pm,
          "waypoint ready after re-authorization");
#if SKY_Z129_MODE == SKY_Z129_OFF
    uint32_t writes_before_cal = writes;
    s5 = 1u;
    sample_ms(30u, 0u);
    s5 = 0u;
    sample_ms(500u, 0u);
    feed_fix(0.0, 0.0, 0u, 0u); /* 标定期间 GPS 仍在线，该帧不参与航向融合。 */
    sample_ms(880u, 0u);
    CHECK(bench.attitude.yaw_ref == 2u && !bench.heading.valid && wp->state == SKY_WP_READY &&
          writes == writes_before_cal && !pwm_pm,
          "S5 re-zeros the attitude and drops the fused heading while the waypoint stays ready");
    sample_ms(20u, 1u);
    sample_ms(20u, 0u);
    speed_ms(100u, 2000u, 0u);
    CHECK(bench.app == SKY_APP_RUN && wp->state == SKY_WP_WAIT_HEADING && !bench.heading.valid,
          "start after S5 waits for a new heading");
    feed_fix(0.0, 0.0, 2000u, 0u);
    speed_ms(100u, 2000u, 0u);
    CHECK(bench.heading.state == SKY_HEADING_ALIGN && wp->state == SKY_WP_WAIT_HEADING,
          "one fix aligns the heading but does not steer");
#else
    sample_ms(20u, 1u);
    sample_ms(20u, 0u);
    speed_ms(100u, 2000u, 0u);
#endif
    feed_fix(0.0, 0.0, 2000u, 0u);
    speed_ms(200u, 2000u, 0u);
    CHECK(bench.heading.valid && c->state == SKY_HCTRL_AUTO && wp->state == SKY_WP_NAVIGATING,
          "navigation resumes with a fresh fused heading");

    uart_room = 0u;
    mock_imu.hang = 1u;
    speed_ms(40u, 2000u, 0u);
    CHECK(wp->state == SKY_WP_INVALID && wp->reason == SKY_WP_REASON_IMU_LOST && bench.app == SKY_APP_STANDBY &&
          steer_us == SKY_SERVO_CENTER_US && !c->request_pm && !pwm_pm && bench.motor.state == SKY_BLDC_IDLE,
          "IMU loss stops the car and clears the old steering request with the UART blocked");
    uart_room = 12u;
    mock_imu.online = 0u;
}

static void test_waypoint_commands(void)
{
    sky_waypoint_t *wp = &bench.waypoint;
    sky_heading_ctrl_t *c = &bench.heading_ctrl;
    mock_imu.online = 1u;
    boot(0u, 1u);
    sky_heading_ctrl_set_target(c, 1234);
    wp->enabled = 1u;
    wp_target(82.45, 50.0);
    sample_ms(2000u, 0u);
    feed_fix(0.0, 0.0, 0u, 0u);
    sample_ms(20u, 1u);
    CHECK(bench.app == SKY_APP_RUN && wp->state == SKY_WP_WAIT_HEADING, "start and waypoint arm together");
    wp_target(82.45, 60.0);
    wp_target(82.45, 70.0);
    sample_ms(10u, 0u);
    CHECK(wp->state == SKY_WP_INVALID && wp->stop_request && bench.app == SKY_APP_STANDBY &&
          bench.motor.state == SKY_BLDC_STOPPING && bench.speed.mode == SKY_SPEED_OFF && !bench.gate.fault,
          "multiple replacements at start use the normal stop sequence");
    sample_ms(110u, 0u);
    sample_ms(20u, 1u);
    sample_ms(110u, 0u);
    CHECK(wp->ready && bench.app == SKY_APP_STANDBY && !pwm_pm, "replacement needs a separate S2 start");
    feed_fix(0.0, 0.0, 0u, 0u);
    sample_ms(20u, 1u);
    speed_ms(120u, 2000u, 0u);
    CHECK(c->state == SKY_HCTRL_AUTO && wp->state == SKY_WP_NAVIGATING, "tracking replacement");
    sky_waypoint_clear_target(wp);
    speed_ms(10u, 2000u, 0u);
    CHECK(bench.app == SKY_APP_STANDBY && bench.motor.state == SKY_BLDC_STOPPING &&
          wp->state == SKY_WP_INVALID && !wp->target.valid && !c->request_pm && !bench.gate.fault,
          "clearing a live target goes through the application and gate");
    sample_ms(100u, 0u);
    sample_ms(20u, 1u);
    sample_ms(30u, 0u);
    CHECK(wp->state == SKY_WP_WAIT_TARGET && !wp->ready && !pwm_pm, "acknowledgement cannot invent a target");
    wp_target(82.45, 50.0);
    sample_ms(110u, 0u);
    sample_ms(20u, 1u);
    speed_ms(120u, 2000u, 0u);
    CHECK(bench.app == SKY_APP_RUN && c->state == SKY_HCTRL_AUTO, "restarted with a new target");
    wp->enabled = 0u;
    speed_ms(40u, 2000u, 0u);
    CHECK(wp->state == SKY_WP_OFF && bench.app == SKY_APP_STANDBY && !pwm_pm &&
          c->enabled == SKY_HCTRL_ENABLED && c->mode == SKY_HCTRL_FIXED && c->target_cdeg == 1234u,
          "disabling navigation stops before restoring the independent target");
    mock_imu.online = 0u;
}
#endif

int main(void)
{
    puts("== TC377 V0.13 speed PI, S2-S5, steering PD, GPS waypoint, IMU660RA, attitude, TAU1201, heading, optional mini-Z-129 & UART ==");
    test_mainboard_pins();
    test_key_events();
    test_profile(0u);
    test_profile(UINT32_MAX - 150000u);  /* 缓升时回绕 */
    test_stop_during_ramp();
    test_skipped_ticks();
    test_app_and_gate();
    test_timeout_recovery();
    test_front_serial();
    test_menu();
    test_timed_decel();
    test_timed();
    test_core_services();
    test_serial();
    test_bds3650_feedback();
    test_feedback_measurements();
    test_feedback_serial_and_s2();
    test_speed_commands();
    test_speed_faults();
    test_loaded_hall_start();
    test_closed_loop_plant();
    test_steering_limits();
    test_steering_keys();
    test_steering_with_drive();
    test_steering_faults();
    test_gps_bench();
#if SKY_IMU_ENABLED
    test_wingless_control();
    test_trial_menu();
    test_trials();
    test_heading_control_bench();
    test_waypoint_bench();
    test_waypoint_commands();
    test_imu_stream();
    test_imu_errors();
#if SKY_Z129_MODE == SKY_Z129_OFF
    test_imu_rezero();
#endif
#else
    CHECK(bench.imu.device.state == SKY_IMU_OFF && !bench.imu.valid, "P4 released with IMU disabled");
#endif
#if SKY_Z129_MODE != SKY_Z129_OFF
    test_angle_calibration();
    test_angle_io();
#endif
    clock_ok = 0u;
    boot(0u, 1u);
    for (unsigned i = 0u; i < 20u; ++i)
    {
        advance(0u, 1u);
    }
    CHECK(bench.app == SKY_APP_FAULT && !writes && strstr(uart_text, "fault=CLOCK"),
          "timebase failure prevents start and still reports fault");
    clock_ok = 1u;
    boot(0u, 0u);
    sample_ms(20u, 0u);
    sample_ms(500u, 1u);
    CHECK(bench.motor.state == SKY_BLDC_DISABLED && bench.app == SKY_APP_FAULT && !writes &&
          bench.gate.fault == SKY_FAULT_PWM_INIT,
          "failed PWM init inhibits start");
    printf("  UART bytes: longest control record %u, longest NAV record %u\n", max_line, max_nav);
    CHECK(max_line < sizeof(worker.debug.line) && max_nav < sizeof(worker.debug.line),
          "both records fit the line buffer");
    /* 主记录 10 Hz 加导航记录 2 Hz 的总字节数须低于 115200 8N1 的每秒额度。 */
    CHECK(max_line * 10u + max_nav * 2u < 11520u,
          "control and NAV records fit the nominal 115200 8N1 budget");
    return sky_test_result();
}
