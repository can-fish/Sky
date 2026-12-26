#include "sky_test.h"
#include "code/bsp/sky_dl1b.h"
#include <string.h>

static uint8_t regs[512];
static unsigned writes;
static int offline;

uint8_t sky_dl1b_write(uint16_t reg, const uint8_t *data, unsigned n)
{
    if (offline || reg + n > sizeof(regs)) { return 0; }
    ++writes;
    memcpy(regs + reg, data, n);
    if (reg == 0x86) { regs[0x31] &= ~1u; }
    return 1;
}

uint8_t sky_dl1b_read(uint16_t reg, uint8_t *data, unsigned n)
{
    if (offline || reg + n > sizeof(regs)) { return 0; }
    memcpy(data, regs + reg, n);
    return 1;
}

int main(void)
{
    sky_dl1b_t d = {0};
    puts("== DL1B / VL53L1X register simulation ==");
    CHECK(sky_dl1b_poll(&d, 10000) && d.sample.status == DL1B_ID && !writes,
          "wrong chip is never configured");
    regs[0x10f] = 0xea; regs[0x110] = 0xcc;
    CHECK(sky_dl1b_poll(&d, 1010000) && d.sample.status == DL1B_BOOT && !writes, "boot not ready");
    regs[0xe5] = 1; regs[0xdf] = 100;
    CHECK(sky_dl1b_poll(&d, 2010000) && regs[0x87] == 0x40 && regs[0x5f] == 0xad &&
          regs[0x62] == 0xc6 && regs[0x6f] == (6450 & 255), "timed long ranging");
    regs[0x31] = 1;
    CHECK(!sky_dl1b_poll(&d, 2070000) && regs[8] == 9 && !d.sample.front.valid, "discard calibration");
    regs[0x31] = 1; regs[0x89] = 9; regs[0x8b] = 1;
    regs[0x96] = 4; regs[0x97] = 210;
    CHECK(sky_dl1b_poll(&d, 2130000) && d.sample.front.valid &&
          d.sample.front.distance_mm == 1234 && !regs[0x31], "big endian mm and interrupt clear");
    regs[0x31] = 1;
    CHECK(!sky_dl1b_poll(&d, 2190000) && d.sample.front.t_capture_us == 2130000, "duplicate");
    regs[0x31] = 1; regs[0x89] = 4; regs[0x8b]++;
    CHECK(sky_dl1b_poll(&d, 2250000) && !d.sample.front.valid &&
          d.sample.status == DL1B_RANGE && !d.sample.front.distance_mm, "bad signal");
    regs[0x31] = 1; regs[0x89] = 9; regs[0x8b]++; regs[0x96] = 0xff;
    CHECK(sky_dl1b_poll(&d, 2310000) && !d.sample.front.valid, "out of bounds");
    CHECK(sky_dl1b_poll(&d, 2520000) && d.sample.status == DL1B_TIMEOUT, "no data timeout");
    offline = 1;
    CHECK(sky_dl1b_poll(&d, 3520000) && d.sample.status == DL1B_BUS, "offline");
    offline = 0;
    CHECK(!sky_dl1b_poll(&d, 3600000) && sky_dl1b_poll(&d, 4520000) &&
          d.sample.status == DL1B_WAIT, "delayed reconnect");
    regs[0x31] = 1;
    sky_dl1b_poll(&d, 4580000);
    regs[0x31] = 1; regs[0x96] = 1;
    CHECK(sky_dl1b_poll(&d, 4640000) && d.sample.front.valid, "recovered");
    offline = 1;
    CHECK(sky_dl1b_poll(&d, 4650000) && !d.sample.front.valid, "disconnect invalidates immediately");
    return sky_test_result();
}
