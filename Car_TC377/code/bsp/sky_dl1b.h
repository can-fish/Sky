#ifndef SKY_DL1B_H
#define SKY_DL1B_H
#include "code/common/sky_contracts.h"

#ifndef SKY_DL1B_ENABLED
#define SKY_DL1B_ENABLED 1
#endif
/* Override to 60 for an A/B test without changing the IRQ or recovery logic. */
#ifndef SKY_DL1B_PERIOD_MS
#define SKY_DL1B_PERIOD_MS 80u
#endif
#define SKY_DL1B_POLL_US 5000u
#define SKY_DL1B_MAX_AGE_US 150000u
#define SKY_DL1B_TIMEOUT_US 200000u

enum { DL1B_CAL = 1, DL1B_FIRST, DL1B_NEXT, DL1B_DUP, DL1B_IRQ };
enum { DL1B_CLEAR_UNKNOWN, DL1B_CLEAR_RELEASED, DL1B_CLEAR_ASSERTED };
enum { DL1B_REC_NONE, DL1B_REC_LIGHT, DL1B_REC_FULL, DL1B_REC_BACKOFF };
static inline const char *sky_dl1b_stage(uint8_t stage)
{
    switch (stage) {
    case DL1B_CAL: return "CAL";
    case DL1B_FIRST: return "FIRST";
    case DL1B_NEXT: return "NEXT";
    case DL1B_DUP: return "DUP";
    case DL1B_IRQ: return "IRQ";
    default: return "?";
    }
}

static inline const char *sky_dl1b_clear_bit(uint8_t state)
{
    return state == DL1B_CLEAR_RELEASED ? "0" : state == DL1B_CLEAR_ASSERTED ? "1" : "?";
}

static inline const char *sky_dl1b_recovery(uint8_t recovery)
{
    switch (recovery) {
    case DL1B_REC_LIGHT: return "LIGHT";
    case DL1B_REC_FULL: return "FULL";
    case DL1B_REC_BACKOFF: return "BACKOFF";
    default: return "NONE";
    }
}

typedef struct {
    sky_dl1b_sample_t sample;
    uint32_t last_poll, since, pending_us;
    uint16_t pending_mm;
    uint8_t phase, stream, seen, await_release, have_capture, polls, stage;
    uint8_t pending, pending_status;
} sky_dl1b_t;

/* Call from CPU2 only. Returns 1 when to publish data or diagnostics.
 * Diagnostic-only updates do not advance front.seq or front.t_capture_us. */
uint8_t sky_dl1b_poll(sky_dl1b_t *d, uint32_t now);
uint8_t sky_dl1b_port_init(void (*service)(void));
void sky_dl1b_xs_release(uint8_t release);
uint8_t sky_dl1b_xs_level(void);
uint8_t sky_dl1b_read(uint16_t reg, uint8_t *data, unsigned n);
uint8_t sky_dl1b_write(uint16_t reg, const uint8_t *data, unsigned n);
#endif
