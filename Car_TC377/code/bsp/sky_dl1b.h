#ifndef SKY_DL1B_H
#define SKY_DL1B_H
#include "code/common/sky_contracts.h"

#ifndef SKY_DL1B_ENABLED
#define SKY_DL1B_ENABLED 1
#endif
#define SKY_DL1B_MAX_AGE_US 150000u

typedef struct {
    sky_dl1b_sample_t sample;
    uint32_t last_poll, since;
    uint8_t phase, stream, seen;
} sky_dl1b_t;

/* Call from CPU2 only. Returns 1 on new data or a state change. */
uint8_t sky_dl1b_poll(sky_dl1b_t *d, uint32_t now);
uint8_t sky_dl1b_port_init(void (*service)(void));
uint8_t sky_dl1b_read(uint16_t reg, uint8_t *data, unsigned n);
uint8_t sky_dl1b_write(uint16_t reg, const uint8_t *data, unsigned n);
#endif
