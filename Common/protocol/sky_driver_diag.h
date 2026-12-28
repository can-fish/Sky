#ifndef SKY_DRIVER_DIAG_H
#define SKY_DRIVER_DIAG_H
#include <stdint.h>

/* Idle SPDOUT: 20% duty, one frequency per status. Real speed always takes priority. */
enum {
    DD_NONE, DD_CLOCK, DD_INHIBIT, DD_ENABLE, DD_CAPTURE, DD_PERIOD, DD_WIDTH,
    DD_START, DD_TIMEOUT, DD_HIGH, DD_SERVICE, DD_HEARTBEAT,
    DD_EN_OFF, DD_REARM, DD_READY, DD_SYNC, DD_ACTIVE,
    DD_OVERCURRENT, DD_BATTERY, DD_HOT, DD_BRAKE, DD_DIR,
    DD_ADC_ZERO, DD_ADC_WAIT, DD_ADC_READY, DD_ADC_ACTIVE, DD_ADC_CONFLICT,
    DD_COUNT
};
static inline uint32_t driver_diag_hz(unsigned code) { return 350u+code*50u; }
static inline uint8_t driver_diag_decode(uint32_t clock, uint32_t ticks, uint32_t high)
{
    if (!ticks || ticks>0xffffffu || high>=ticks || high*100u<ticks*17u ||
        high*100u>ticks*23u) { return DD_NONE; }
    uint32_t hz=clock/ticks;
    if (hz<390u || hz>driver_diag_hz(DD_COUNT-1u)+10u) { return DD_NONE; }
    unsigned code=(hz-350u+25u)/50u;
    uint32_t center=driver_diag_hz(code);
    return hz+10u>=center && hz<=center+10u ? (uint8_t)code : DD_NONE;
}
#endif
