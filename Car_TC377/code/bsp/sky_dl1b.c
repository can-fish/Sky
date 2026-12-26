#include "code/bsp/sky_dl1b.h"

enum { POWER_UP, RETRY, CALIBRATE, MEASURE };
enum { MODE = 0x87, CLEAR_IRQ = 0x86, READY = 0x31, RESULT = 0x89 };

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

static sky_dl1b_status_t start_sensor(void)
{
    uint8_t b[4];
    if (!sky_dl1b_read(0x010f, b, 2)) { return DL1B_BUS; }
    if (word(b) != 0xeaccu) { return DL1B_ID; }
    if (!sky_dl1b_read(0xe5, b, 1)) { return DL1B_BUS; }
    if (!(b[0] & 1u)) { return DL1B_BOOT; }
    if (!put(MODE, 0) || !sky_dl1b_write(0x2d, config, sizeof(config)) ||
        !sky_dl1b_read(0xde, b, 2)) { return DL1B_BUS; }
    uint32_t pll = word(b) & 0x3ffu;
    if (!pll) { return DL1B_BOOT; }
    uint32_t period = pll * 60u * 1075u / 1000u;
    for (unsigned i = 0; i < 4; ++i) { b[i] = (uint8_t)(period >> (24u - 8u*i)); }
    return sky_dl1b_write(0x6c, b, 4) && put(CLEAR_IRQ, 1) && put(MODE, 0x40)
        ? DL1B_WAIT : DL1B_BUS;
}

static uint8_t fail(sky_dl1b_t *d, uint32_t now, sky_dl1b_status_t status)
{
    d->phase = RETRY;
    d->since = now;
    d->sample.status = status;
    d->sample.front = (sky_front_range_t){ .seq = d->sample.front.seq, .t_capture_us = now };
    return 1;
}

uint8_t sky_dl1b_poll(sky_dl1b_t *d, uint32_t now)
{
    uint8_t b[15];
    if (now - d->last_poll < 5000u) { return 0; }
    d->last_poll = now;
    if (d->phase == POWER_UP || d->phase == RETRY)
    {
        if (now - d->since < (d->phase == RETRY ? 1000000u : 10000u)) { return 0; }
        sky_dl1b_status_t status = start_sensor();
        if (status != DL1B_WAIT) { return fail(d, now, status); }
        d->phase = CALIBRATE;
        d->seen = 0;
        d->since = now;
        d->sample.status = DL1B_WAIT;
        return 1;
    }
    if (now - d->since > 200000u) { return fail(d, now, DL1B_TIMEOUT); }
    if (!sky_dl1b_read(READY, b, 1)) { return fail(d, now, DL1B_BUS); }
    if (!(b[0] & 1u)) { return 0; }
    if (d->phase == CALIBRATE)
    {
        /* Discard initial VHV calibration measurement. */
        if (!put(CLEAR_IRQ, 1) || !put(MODE, 0) || !put(8, 9) || !put(11, 0) ||
            !put(MODE, 0x40)) { return fail(d, now, DL1B_BUS); }
        d->phase = MEASURE;
        d->since = now;
        return 0;
    }
    if (!sky_dl1b_read(RESULT, b, sizeof(b)) || !put(CLEAR_IRQ, 1))
    {
        return fail(d, now, DL1B_BUS);
    }
    if (d->seen && d->stream == b[2]) { return 0; }
    d->seen = 1;
    d->stream = b[2];
    d->since = now;
    d->sample.raw_status = b[0] & 31u;
    uint16_t mm = word(b + 13);
    uint8_t valid = d->sample.raw_status == 9u && d->stream && mm >= 40u && mm <= 4000u;
    d->sample.status = valid ? DL1B_OK : DL1B_RANGE;
    d->sample.front = (sky_front_range_t){
        .seq = d->sample.front.seq + 1u, .t_capture_us = now,
        .distance_mm = valid ? mm : 0u, .valid = valid, .quality = valid ? 100u : 0u
    };
    return 1;
}
