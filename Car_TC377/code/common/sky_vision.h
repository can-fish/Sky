#ifndef SKY_VISION_H
#define SKY_VISION_H
#include "code/common/sky_sync.h"
#include <stdint.h>

#define SV_BYTES 15040u
#define SV_CHUNK 470u
#define SV_DEFAULT {0, 100, 100, 128}
typedef struct {
    /* Each single-slot mailbox stays immutable until acknowledged. */
    volatile uint32_t posted, consumed, displayed;
    volatile uint32_t request, captured;
    uint32_t camera_seq, camera_dropped, camera_us;
    uint8_t down[SV_BYTES], up[SV_BYTES];
} sky_images_t;
extern sky_images_t g_sky_images;

typedef struct {
    uint32_t replay;
    uint8_t model[8];
    uint8_t param[4]; /* mode, brightness+100, contrast %, threshold */
    uint8_t save;     /* 0 RAM, 1 saved, 2 failed */
} sky_tuning_t;

static inline uint8_t sky_adjust(uint8_t g, const uint8_t *p)
{
    if (!p[0]) { return g; }
    int v = ((int)g - 128) * p[2] / 100 + 28 + p[1];
    if (p[0] == 2u) { return v >= p[3] ? 255u : 0u; }
    return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
}

#endif
