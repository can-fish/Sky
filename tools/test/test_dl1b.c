#include "sky_test.h"
#include "code/bsp/sky_dl1b.h"
#include <string.h>

static uint8_t regs[512];
static unsigned reads, writes, configs, results, clears;
static uint8_t xs, xs_stuck_low;
static uint8_t offline, stuck_ready, active_low, fail_clear;
static unsigned trace_n;
static char trace[128];

void sky_dl1b_xs_release(uint8_t release)
{
    xs = release;
    if (!xs) { regs[0x87] = 0; }
}

uint8_t sky_dl1b_xs_level(void)
{
    return xs && !xs_stuck_low;
}

static void log_op(char op)
{
    if (trace_n < sizeof(trace) - 1u) { trace[trace_n++] = op; trace[trace_n] = 0; }
}

static void signal_ready(uint8_t active)
{
    regs[0x31] = (uint8_t)((regs[0x31] & ~1u) | (active != active_low));
}

uint8_t sky_dl1b_write(uint16_t reg, const uint8_t *data, unsigned n)
{
    if (offline || reg + n > sizeof(regs) || (reg == 0x86 && fail_clear)) { return 0; }
    ++writes;
    if (reg == 0x87) { CHECK(!data[0] || data[0] == 0x21, "vendor mode only"); }
    CHECK(reg != 0 && xs, "no software reset or writes during shutdown");
    memcpy(regs + reg, data, n);
    if (reg == 1)
    {
        ++configs;
        CHECK(n == 135 && data[0] == 0x29 && data[134] == 0x21, "vendor burst");
        if (!active_low) { regs[0x30] &= ~0x10u; }
        signal_ready(stuck_ready);
    }
    if (reg == 0x87) { log_op(data[0] ? 'S' : 'X'); }
    if (reg == 0x86)
    {
        ++clears;
        log_op('C');
        if (!stuck_ready) { signal_ready(0); }
    }
    return 1;
}

uint8_t sky_dl1b_read(uint16_t reg, uint8_t *data, unsigned n)
{
    ++reads;
    CHECK(xs, "no I2C during shutdown");
    if (offline || reg + n > sizeof(regs)) { return 0; }
    if (reg == 0x89) { CHECK(n == 1, "individual status"); ++results; log_op('R'); }
    if (reg == 0x96) { CHECK(n == 2, "direct distance"); log_op('D'); }
    if (reg == 0x31) { log_op('P'); }
    memcpy(data, regs + reg, n);
    return 1;
}

static void reset_fixture(void)
{
    memset(regs, 0, sizeof(regs));
    reads = writes = configs = results = clears = trace_n = 0;
    xs = 1;
    xs_stuck_low = 0;
    trace[0] = 0;
    offline = stuck_ready = fail_clear = 0;
    active_low = 1;
    regs[0x10f] = 0xea; regs[0x110] = 0xcc;
    regs[0xe5] = 1; regs[0xdf] = 100;
}

static void frame(uint8_t stream, uint8_t status, uint16_t mm)
{
    signal_ready(1);
    regs[0x89] = status | 0x80u; regs[0x8b] = stream;
    regs[0x96] = (uint8_t)(mm >> 8); regs[0x97] = (uint8_t)mm;
}

static void calibrate(sky_dl1b_t *d, uint32_t t)
{
    signal_ready(1);
    CHECK(sky_dl1b_poll(d, t) && regs[8] == 0x81 && !d->sample.front.valid,
          "discard calibration and publish diagnostics");
}

static int start_vendor(sky_dl1b_t *d, uint32_t t)
{
    unsigned before = configs;
    uint32_t count = d->sample.reset_count;
    unsigned transactions = reads + writes;
    CHECK(sky_dl1b_poll(d, t) && !xs && !d->sample.front.valid &&
          !d->sample.run_mode && !d->sample.frame_history, "reset clears stale data");
    CHECK(!sky_dl1b_poll(d, t + 5000u) && !xs, "hold XS low for 10 ms");
    CHECK(sky_dl1b_poll(d, t + 10000u) && xs && configs == before &&
          d->sample.reset_count == count + 1u, "release reset before configuration");
    CHECK(!sky_dl1b_poll(d, t + 55000u) && reads + writes == transactions,
          "no I2C until 50 ms after XS release");
    return sky_dl1b_poll(d, t + 60000u) && configs == before + 1u &&
           d->sample.xs_held == 0 && d->sample.xs_released == 1;
}

static void test_boot_retry(void)
{
    reset_fixture();
    sky_dl1b_t d = {0};
    sky_dl1b_poll(&d, 10000);
    offline = 1;
    xs_stuck_low = 1;
    CHECK(sky_dl1b_poll(&d, 20000) && xs && !reads, "release without I2C");
    CHECK(sky_dl1b_poll(&d, 120000) && d.sample.status == DL1B_BUS &&
          !d.sample.xs_released && !configs, "XS stays low and sensor does not boot");
    xs_stuck_low = 0;
    sky_dl1b_poll(&d, 1120000);
    CHECK(sky_dl1b_poll(&d, 1130000) && xs && !configs, "retry release");
    CHECK(!sky_dl1b_poll(&d, 1180000) && !configs, "transient boot NACK");
    offline = 0;
    regs[0xe5] = 2;
    CHECK(!sky_dl1b_poll(&d, 1185000) && !configs, "wait for firmware bit zero");
    regs[0xe5] = 3;
    CHECK(sky_dl1b_poll(&d, 1190000) && configs == 1 && d.sample.run_mode == 33,
          "configure only after boot");
}

static void test_start_and_frames(void)
{
    reset_fixture();
    sky_dl1b_t d = {0};
    regs[0x10f] = 0;
    CHECK(!sky_dl1b_poll(&d, 5000) && !writes, "power-up delay");
    sky_dl1b_poll(&d, 10000);
    sky_dl1b_poll(&d, 20000);
    CHECK(sky_dl1b_poll(&d, 70000) && d.sample.status == DL1B_ID && !writes,
          "wrong chip is never configured");
    regs[0x10f] = 0xea; regs[0xe5] = 0;
    CHECK(sky_dl1b_poll(&d, 1070000) && sky_dl1b_poll(&d, 1080000) &&
          sky_dl1b_poll(&d, 1180000) && d.sample.status == DL1B_BOOT && !configs,
          "boot not ready");
    regs[0xe5] = 1;
    const uint32_t interval = 80000u;
    const uint32_t first = 2300000u + interval;
    CHECK(start_vendor(&d, 2180000) && regs[0x87] == 0x21 && regs[0x5f] == 0x65 &&
          regs[0x62] == 0x87 && regs[0x30] == 0x11 &&
          !d.sample.ready_level, "vendor mode, active-low IRQ");
    calibrate(&d, 2300000);
    frame(255, 9, 1234);
    trace_n = 0; trace[0] = 0;
    CHECK(!sky_dl1b_poll(&d, 2304999) && !results, "5 ms poll interval retained");
    CHECK(sky_dl1b_poll(&d, first) && d.sample.front.valid &&
          d.sample.front.distance_mm == 1234 && (regs[0x31] & 1u) &&
          d.sample.frame_history == 1u && d.sample.current_frame == 255u &&
          d.sample.ready_count == 2u && d.sample.clear_state == DL1B_CLEAR_RELEASED &&
          !strcmp(trace, "PCRDP"), "READY, clear, status, distance, READY readback");
    frame(128, 9, 1500);
    CHECK(sky_dl1b_poll(&d, first + interval) && d.sample.front.valid &&
          d.sample.prev_frame == 255u && d.sample.current_frame == 128u &&
          d.sample.frame_history == 2u && d.sample.frame_interval_us == interval,
          "true VL53L1X stream wrap advances with measured interval");
    frame(128, 9, 1111);
    CHECK(sky_dl1b_poll(&d, first + 2u * interval) && d.sample.front.t_capture_us == first + interval &&
          d.sample.front.seq == 2 && d.sample.front.distance_mm == 1500 &&
          d.sample.duplicate_count == 1 && d.sample.prev_frame == d.sample.current_frame,
          "duplicate updates diagnostics only");
    frame(129, 9, 1000);
    regs[0x89] = 0x09; /* low bits alone must not validate the result */
    CHECK(sky_dl1b_poll(&d, first + 3u * interval) && !d.sample.front.valid &&
          d.sample.status == DL1B_RANGE && !d.sample.front.distance_mm && d.sample.raw_mm == 1000, "bad signal");
    frame(130, 9, 4001);
    CHECK(sky_dl1b_poll(&d, first + 4u * interval) && !d.sample.front.valid, "out of bounds");
    frame(0, 9, 1000);
    CHECK(sky_dl1b_poll(&d, first + 5u * interval) && !d.sample.front.valid, "stream zero remains invalid");
    frame(1, 9, 1000);
    CHECK(sky_dl1b_poll(&d, first + 6u * interval) && d.sample.front.valid && d.sample.duplicate_count == 1,
          "fresh stream after an invalid zero sample");
}

static void test_polarity(void)
{
    reset_fixture();
    active_low = 1;
    sky_dl1b_t d = {0};
    CHECK(start_vendor(&d, 10000) && !d.sample.ready_level &&
          (regs[0x31] & 1u), "honor active-low mux readback");
    CHECK(!sky_dl1b_poll(&d, 75000) && !d.sample.ready_count, "high is inactive");
    calibrate(&d, 90000);
    frame(1, 9, 500);
    CHECK(sky_dl1b_poll(&d, 170000) && d.sample.front.valid &&
          d.sample.clear_state == DL1B_CLEAR_RELEASED && (regs[0x31] & 1u),
          "active-low READY asserted then released");
}

static void test_duplicate_restart(void)
{
    reset_fixture();
    sky_dl1b_t d = {0};
    start_vendor(&d, 10000);
    calibrate(&d, 90000);
    frame(3, 9, 500);
    sky_dl1b_poll(&d, 170000);
    for (unsigned i = 1; i <= 40; ++i)
    {
        if (i == 16 || i == 32) { frame(3, 9, 600); }
        sky_dl1b_poll(&d, 170000 + SKY_DL1B_POLL_US * i);
    }
    frame(4, 9, 600);
    CHECK(sky_dl1b_poll(&d, 375000) && d.sample.status == DL1B_TIMEOUT &&
          d.sample.timeout_stage == DL1B_DUP && d.sample.regs_ok &&
          d.sample.polls == 40u && d.sample.stream == 4u && d.sample.mode == 33u &&
          d.sample.duplicate_count == 2u && d.sample.recovery == DL1B_REC_LIGHT &&
          !d.sample.front.valid && d.sample.front.t_capture_us == 170000 &&
          d.sample.front.seq == 1u, "duplicates cannot postpone deadline or admit late sample");
    trace_n = 0; trace[0] = 0;
    CHECK(sky_dl1b_poll(&d, 380000) && !strcmp(trace, "XCPS") && configs == 1 &&
          regs[0x87] == 0x21 &&
          d.sample.status == DL1B_TIMEOUT && !d.sample.front.valid,
          "lightweight stop, clear, read back, start without a config rewrite");
    frame(3, 9, 700);
    CHECK(sky_dl1b_poll(&d, 460000) && !d.sample.front.valid &&
          d.sample.raw_mm == 700 && d.sample.duplicate_count == 3u, "cached stream does not end recovery");
    frame(4, 9, 900);
    CHECK(sky_dl1b_poll(&d, 540000) && d.sample.front.valid && d.sample.front.seq == 2 &&
          d.sample.recovery == DL1B_REC_NONE && !d.sample.frame_interval_us,
          "a new acknowledged frame ends light recovery without inventing an interval");
}

static void test_vendor_stream_stall(void)
{
    reset_fixture();
    sky_dl1b_t d = {0};
    start_vendor(&d, 10000);
    calibrate(&d, 90000);
    frame(1, 9, 500);
    sky_dl1b_poll(&d, 170000);
    for (unsigned i = 1; i <= 39; ++i)
    {
        if (i == 16) { frame(1, 9, 700); }
        sky_dl1b_poll(&d, 170000 + 5100u * i);
    }
    CHECK(sky_dl1b_poll(&d, 374000) && d.sample.timeout_stage == DL1B_DUP &&
          d.sample.polls == 39 && d.sample.mux == 17 && d.sample.gpio == 3 &&
          d.sample.mode == 33 && d.sample.stream == 1 && !d.sample.front.valid,
          "reproduce DUP,39,17,3,33,1");
    CHECK(sky_dl1b_poll(&d, 379000) && regs[0x87] == 0x21 &&
          d.sample.run_mode == 33 && !d.sample.front.valid, "stay in vendor mode after DUP");
    frame(1, 9, 700);
    CHECK(sky_dl1b_poll(&d, 434000) && !d.sample.front.valid &&
          d.sample.front.t_capture_us == 170000, "same stream cannot revive distance");
    frame(2, 9, 800);
    CHECK(sky_dl1b_poll(&d, 489000) && d.sample.front.valid &&
          d.sample.front.distance_mm == 800 && d.sample.run_mode == 33,
          "fresh stream restores ranging");
    sky_dl1b_poll(&d, 694000);
    sky_dl1b_poll(&d, 699000);
    sky_dl1b_poll(&d, 904000);
    CHECK(start_vendor(&d, 909000) && d.sample.run_mode == 33 &&
          regs[0x87] == 0x21 && !d.sample.front.valid, "full init restores vendor mode");
}

static void test_stuck_ready(void)
{
    reset_fixture();
    sky_dl1b_t d = {0};
    start_vendor(&d, 10000);
    calibrate(&d, 90000);
    frame(3, 9, 500);
    sky_dl1b_poll(&d, 170000);
    stuck_ready = 1;
    frame(4, 9, 700);
    CHECK(sky_dl1b_poll(&d, 250000) && d.sample.clear_state == DL1B_CLEAR_ASSERTED &&
          d.sample.front.t_capture_us == 170000 && d.sample.front.seq == 1u,
          "cannot publish a candidate whose interrupt did not release");
    unsigned prior_clears = clears;
    CHECK(sky_dl1b_poll(&d, 255000) && results == 2u && clears == prior_clears &&
          d.sample.ready_count == 4u, "stuck READY is counted, not reprocessed");
    CHECK(sky_dl1b_poll(&d, 375000) && d.sample.timeout_stage == DL1B_IRQ &&
          !d.sample.front.valid, "stuck READY diagnosed at the unchanged timeout");
    sky_dl1b_poll(&d, 380000);
    CHECK(sky_dl1b_poll(&d, 585000) && d.sample.recovery == DL1B_REC_FULL &&
          !d.sample.front.valid && configs == 1u, "light restart timeout escalates to full init");
    stuck_ready = 0;
    CHECK(start_vendor(&d, 590000) && configs == 2u && !d.sample.front.valid,
          "complete configuration on next poll, without one-second delay");
    calibrate(&d, 670000);
    frame(1, 9, 800);
    CHECK(sky_dl1b_poll(&d, 750000) && d.sample.recovery == DL1B_REC_NONE &&
          d.sample.front.valid, "full init restores ranged samples");
}

static void test_delayed_ready_release(void)
{
    reset_fixture();
    sky_dl1b_t d = {0};
    start_vendor(&d, 10000);
    calibrate(&d, 90000);
    frame(3, 9, 500);
    sky_dl1b_poll(&d, 170000);
    stuck_ready = 1;
    frame(4, 9, 700);
    CHECK(sky_dl1b_poll(&d, 250000) && d.sample.front.seq == 1u &&
          d.sample.clear_state == DL1B_CLEAR_ASSERTED, "wait for delayed release");
    stuck_ready = 0;
    signal_ready(0);
    CHECK(sky_dl1b_poll(&d, 255000) && d.sample.front.valid &&
          d.sample.front.seq == 2u && d.sample.front.distance_mm == 700u &&
          d.sample.front.t_capture_us == 250000u && d.sample.frame_interval_us == 80000u,
          "release confirms the candidate without restamping it");
}

static void test_disconnect_and_backoff(void)
{
    reset_fixture();
    sky_dl1b_t d = {0};
    start_vendor(&d, 10000);
    calibrate(&d, 90000);
    frame(3, 9, 500);
    sky_dl1b_poll(&d, 170000);
    offline = 1;
    CHECK(sky_dl1b_poll(&d, 175000) && d.sample.status == DL1B_BUS &&
          d.sample.recovery == DL1B_REC_FULL && !d.sample.front.valid &&
          d.sample.front.t_capture_us == 170000, "disconnect invalidates immediately");
    sky_dl1b_poll(&d, 180000);
    sky_dl1b_poll(&d, 190000);
    CHECK(sky_dl1b_poll(&d, 290000) && d.sample.recovery == DL1B_REC_BACKOFF,
          "failed full init enters one-second backoff");
    offline = 0;
    CHECK(!sky_dl1b_poll(&d, 1285000) && configs == 1u &&
          start_vendor(&d, 1290000) && d.sample.status == DL1B_WAIT &&
          configs == 2u && !d.sample.front.valid, "backoff and reconnect");
    calibrate(&d, 1410000);
    frame(1, 9, 1300);
    CHECK(sky_dl1b_poll(&d, 1490000) && d.sample.front.valid, "fresh reading after reconnect");
    frame(2, 9, 1400);
    fail_clear = 1;
    CHECK(sky_dl1b_poll(&d, 1570000) && d.sample.status == DL1B_BUS &&
          d.sample.clear_state == DL1B_CLEAR_UNKNOWN && !d.sample.front.valid &&
          d.sample.front.t_capture_us == 1490000, "clear write failure cannot publish data");
}

static void test_start_timeout_and_timer_wrap(void)
{
    reset_fixture();
    sky_dl1b_t d = { .since = UINT32_MAX - 9999u, .last_poll = UINT32_MAX - 4999u };
    CHECK(start_vendor(&d, 0) && d.sample.status == DL1B_WAIT, "startup with timer wrap");
    for (unsigned i = 1; i <= 40; ++i) { sky_dl1b_poll(&d, 60000u + SKY_DL1B_POLL_US * i); }
    CHECK(sky_dl1b_poll(&d, 265000) && d.sample.status == DL1B_TIMEOUT &&
          d.sample.timeout_stage == DL1B_CAL && d.sample.polls == 40u &&
          d.sample.recovery == DL1B_REC_BACKOFF && !d.sample.front.valid,
          "failed calibration is failed full init, not a soft restart");
    start_vendor(&d, 1265000);
    calibrate(&d, 1385000);
    offline = 1;
    CHECK(sky_dl1b_poll(&d, 1590000) && d.sample.timeout_stage == DL1B_FIRST &&
          !d.sample.regs_ok && d.sample.recovery == DL1B_REC_BACKOFF,
          "first range timeout with missing readback");
}

int main(void)
{
    puts("== DL1B / VL53L1X register simulation ==");
    test_start_and_frames();
    test_boot_retry();
    test_polarity();
    test_duplicate_restart();
    test_vendor_stream_stall();
    test_stuck_ready();
    test_delayed_ready_release();
    test_disconnect_and_backoff();
    test_start_timeout_and_timer_wrap();
    return sky_test_result();
}
