#include "code/bsp/sky_dl1b.h"

enum { POWER_UP, RETRY, RESET_HELD, WAIT_BOOT, CALIBRATE, MEASURE, LIGHT_RESTART, FULL_INIT };
enum { MODE = 0x87, CLEAR_IRQ = 0x86, MUX = 0x30, READY = 0x31, RESULT = 0x89 };
enum { FW_STATUS = 0xe5, TIMED_MODE = 0x40 };
enum { XS_LOW_US = 10000, XS_STARTUP_US = 50000, BOOT_TIMEOUT_US = 100000 };

/* VL53L1X ULD register settings, 0x002d..0x0087, long mode, 50 ms.
 * https://github.com/stm32duino/VL53L1X/blob/main/src/vl53l1x_class.cpp
 * AVDD I/O, active high ready, explicit start, interval set from oscillator. */
static const uint8_t config[] = {
    0x00, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08,
    0x10, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x0F,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b, 0x00, 0x00, 0x02,
    0x0a, 0x21, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8,
    0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00, 0x00, 0x00,
    0xad, 0x0f, 0x00, 0xc6, 0x0d, 0x01, 0x68, 0x00, 0x80, 0x08,
    0xb8, 0x00, 0x00, 0x00, 0x00, 0x0f, 0x89, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00,
    0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00,
    0x00,
};

static uint8_t put(uint16_t reg, uint8_t value)
{
    return sky_dl1b_write(reg, &value, 1);
}

static uint16_t word(const uint8_t *p)
{
    return (uint16_t)((p[0] << 8) | p[1]);
}

static uint8_t ready_active(const sky_dl1b_t *d, uint8_t gpio)
{
    return (gpio & 1u) == d->sample.ready_level;
}

/* ULD: read results before clearing SYSTEM__INTERRUPT_CLEAR. Once cleared,
 * do not service the same READY assertion again until the line releases. */
static uint8_t clear_irq(sky_dl1b_t *d)
{
    uint8_t gpio;
    d->sample.clear_state = DL1B_CLEAR_UNKNOWN;
    if (!put(CLEAR_IRQ, 1) || !sky_dl1b_read(READY, &gpio, 1)) { return 0; }
    d->await_release = ready_active(d, gpio);
    d->sample.clear_state = d->await_release ? DL1B_CLEAR_ASSERTED : DL1B_CLEAR_RELEASED;
    return 1;
}

static sky_dl1b_status_t start_sensor(sky_dl1b_t *d)
{
    uint8_t b[4];
    if (!sky_dl1b_read(0x010f, b, 2)) { return DL1B_BUS; }
    if (word(b) != 0xeaccu) { return DL1B_ID; }
    if (!put(MODE, 0) || !sky_dl1b_write(0x2d, config, sizeof(config)) ||
        !sky_dl1b_read(MUX, b, 1)) { return DL1B_BUS; }
    /* GPIO_HV_MUX__CTRL bit 4 inverts the active level (ST ULD). */
    d->sample.ready_level = !(b[0] & 0x10u);
    if (!sky_dl1b_read(0xde, b, 2)) { return DL1B_BUS; }
    uint32_t pll = word(b) & 0x3ffu;
    if (!pll) { return DL1B_BOOT; }
    uint32_t period = pll * SKY_DL1B_PERIOD_MS * 1075u / 1000u;
    for (unsigned i = 0; i < 4; ++i) { b[i] = (uint8_t)(period >> (24u - 8u*i)); }
    if (!sky_dl1b_write(0x6c, b, 4) || !clear_irq(d) || !put(MODE, TIMED_MODE))
    {
        return DL1B_BUS;
    }
    d->sample.run_mode = TIMED_MODE;
    return DL1B_WAIT;
}

static void invalidate(sky_dl1b_sample_t *s)
{
    /* Retain the last capture timestamp and sequence, not a fault timestamp. */
    s->front.valid = 0;
    s->front.quality = 0;
    s->front.distance_mm = 0;
}

static uint8_t backoff(sky_dl1b_t *d, uint32_t now, sky_dl1b_status_t status)
{
    d->phase = RETRY;
    d->since = now;
    d->sample.status = status;
    d->sample.recovery = DL1B_REC_BACKOFF;
    invalidate(&d->sample);
    return 1;
}

static uint8_t full_init(sky_dl1b_t *d, sky_dl1b_status_t status)
{
    /* Publish invalid before the next poll does the longer configuration write. */
    d->phase = FULL_INIT;
    d->sample.status = status;
    d->sample.recovery = DL1B_REC_FULL;
    invalidate(&d->sample);
    return 1;
}

static uint8_t bus_error(sky_dl1b_t *d, uint32_t now)
{
    if (d->phase == CALIBRATE || d->sample.recovery == DL1B_REC_FULL)
    {
        return backoff(d, now, DL1B_BUS);
    }
    return full_init(d, DL1B_BUS);
}

static void measurement_window(sky_dl1b_t *d, uint32_t now, uint8_t stage)
{
    d->since = now;
    d->polls = 0;
    d->stage = stage;
    d->have_capture = 0;
    d->pending = 0;
}

static uint8_t timeout(sky_dl1b_t *d, uint32_t now)
{
    /* Capture before recovery changes the registers. Never accept a late range. */
    sky_dl1b_sample_t *s = &d->sample;
    uint8_t b[2];
    s->timeout_stage = d->stage;
    s->polls = d->polls;
    s->regs_ok = sky_dl1b_read(MUX, b, 2) && sky_dl1b_read(MODE, &s->mode, 1)
                 && sky_dl1b_read(RESULT + 2, &s->stream, 1);
    if (s->regs_ok) { s->mux = b[0]; s->gpio = b[1]; }

    if (d->phase == CALIBRATE || s->recovery == DL1B_REC_FULL)
    {
        return backoff(d, now, DL1B_TIMEOUT);
    }
    if (s->recovery == DL1B_REC_LIGHT)
    {
        return full_init(d, DL1B_TIMEOUT);
    }
    d->phase = LIGHT_RESTART;
    s->status = DL1B_TIMEOUT;
    s->recovery = DL1B_REC_LIGHT;
    invalidate(s);
    return 1;
}

static uint8_t publish_frame(sky_dl1b_t *d)
{
    sky_dl1b_sample_t *s = &d->sample;
    uint32_t captured = d->pending_us;
    uint16_t mm = d->pending_mm;
    d->pending = 0;
    s->frame_interval_us = d->have_capture ? captured - d->since : 0;
    d->have_capture = 1;
    d->since = captured;
    d->polls = 0;
    d->stage = DL1B_NEXT;
    s->raw_status = d->pending_status;
    uint8_t valid = s->raw_status == 9u && d->stream && mm >= 40u && mm <= 4000u;
    s->status = valid ? DL1B_OK : DL1B_RANGE;
    s->recovery = DL1B_REC_NONE;
    s->front = (sky_front_range_t){
        .seq = s->front.seq + 1u, .t_capture_us = captured,
        .distance_mm = valid ? mm : 0u, .valid = valid, .quality = valid ? 100u : 0u
    };
    return 1;
}

uint8_t sky_dl1b_poll(sky_dl1b_t *d, uint32_t now)
{
    sky_dl1b_sample_t *s = &d->sample;
    uint8_t b[15];
    if (now - d->last_poll < SKY_DL1B_POLL_US) { return 0; }
    d->last_poll = now;

    if (d->phase == POWER_UP || d->phase == RETRY || d->phase == FULL_INIT)
    {
        uint32_t wait = d->phase == POWER_UP ? 10000u : d->phase == RETRY ? 1000000u : 0u;
        if (now - d->since < wait) { return 0; }
        /* XS works even when I2C is unresponsive. Verify ID after boot,
         * before writing any configuration. */
        sky_dl1b_xs_release(0);
        s->xs_held = s->xs_released = 2;
        s->recovery = d->phase == POWER_UP ? DL1B_REC_NONE : DL1B_REC_FULL;
        d->phase = RESET_HELD;
        d->since = now;
        invalidate(s);
        s->status = DL1B_WAIT;
        s->run_mode = s->frame_history = s->raw_status = 0;
        s->clear_state = DL1B_CLEAR_UNKNOWN;
        s->frame_interval_us = 0;
        return 1;
    }
    if (d->phase == RESET_HELD)
    {
        if (now - d->since < XS_LOW_US) { return 0; }
        s->xs_held = sky_dl1b_xs_level();
        sky_dl1b_xs_release(1);
        if (s->reset_count != UINT32_MAX) { ++s->reset_count; }
        d->phase = WAIT_BOOT;
        d->since = now;
        return 1;
    }
    if (d->phase == WAIT_BOOT)
    {
        if (now - d->since < XS_STARTUP_US) { return 0; }
        s->xs_released = sky_dl1b_xs_level();
        uint8_t ack = sky_dl1b_read(FW_STATUS, b, 1);
        if (!ack || !(b[0] & 1u))
        {
            if (now - d->since < BOOT_TIMEOUT_US) { return 0; }
            return backoff(d, now, ack ? DL1B_BOOT : DL1B_BUS);
        }
        sky_dl1b_status_t status = start_sensor(d);
        if (status != DL1B_WAIT) { return backoff(d, now, status); }
        d->phase = CALIBRATE;
        d->seen = 0;
        measurement_window(d, now, DL1B_CAL);
        s->status = DL1B_WAIT;
        return 1;
    }
    if (d->phase == LIGHT_RESTART)
    {
        /* Keep the previous stream for duplicate checking across a soft restart. */
        if (!put(MODE, 0) || !clear_irq(d) || !put(MODE, TIMED_MODE))
        {
            return full_init(d, DL1B_BUS);
        }
        s->run_mode = TIMED_MODE;
        d->phase = MEASURE;
        measurement_window(d, now, d->await_release ? DL1B_IRQ : DL1B_FIRST);
        return 1;
    }
    if (now - d->since > SKY_DL1B_TIMEOUT_US) { return timeout(d, now); }

    if (!sky_dl1b_read(READY, b, 1)) { return bus_error(d, now); }
    ++d->polls;
    if (!ready_active(d, b[0]))
    {
        d->await_release = 0;
        if (d->pending)
        {
            /* GPIO may release after readback. Keep the original capture time. */
            if (now - d->pending_us <= SKY_DL1B_MAX_AGE_US) { return publish_frame(d); }
            d->pending = 0;
        }
        return 0;
    }
    if (s->ready_count != UINT32_MAX) { ++s->ready_count; }
    if (d->await_release)
    {
        /* Still the same READY assertion. Do not reread or clear its result. */
        if (d->phase == MEASURE && d->stage != DL1B_DUP) { d->stage = DL1B_IRQ; }
        return 1;
    }
    if (d->phase == CALIBRATE)
    {
        /* Discard initial VHV calibration measurement (ST ULD init sequence). */
        if (!clear_irq(d) || !put(MODE, 0) || !put(8, 9) || !put(11, 0) ||
            !put(MODE, TIMED_MODE)) { return bus_error(d, now); }
        d->phase = MEASURE;
        measurement_window(d, now, d->await_release ? DL1B_IRQ : DL1B_FIRST);
        return 1;
    }

    if (!sky_dl1b_read(RESULT, b, sizeof(b))) { return bus_error(d, now); }
    /* VL53L1X wraps 255 -> 128 (UM2356); equality alone means duplicate. */
    uint8_t duplicate = d->seen && d->stream == b[2];
    s->prev_frame = s->current_frame;
    s->current_frame = b[2];
    if (s->frame_history < 2u) { ++s->frame_history; }
    d->stream = b[2];
    d->seen = 1;
    if (duplicate)
    {
        if (s->duplicate_count != UINT32_MAX) { ++s->duplicate_count; }
        d->stage = DL1B_DUP;
    }
    if (!clear_irq(d)) { return bus_error(d, now); }
    if (duplicate) { return 1; }
    d->pending_us = now;
    d->pending_mm = word(b + 13);
    d->pending_status = b[0] & 31u;
    if (d->await_release)
    {
        d->pending = 1;
        d->stage = DL1B_IRQ;
        return 1;
    }
    return publish_frame(d);
}
