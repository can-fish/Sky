#ifndef SKY_VISION_H
#define SKY_VISION_H
#include "code/common/sky_sync.h"
#include <stdint.h>

#define SV_BYTES 15040u
#define SV_CHUNK 470u
#define SV_DEFAULT {0, 100, 100, 128}
#define SV_CAMERA_WORDS 25u
#define SV_TEST_WORDS (SV_CAMERA_WORDS + 4u)
#define SV_DMA_WORDS (SV_TEST_WORDS + 4u)
#define SV_LCD_WORDS (SV_DMA_WORDS + 3u)
#define SV_PREVIEW_WORDS (SV_LCD_WORDS + 6u)
#define SV_PROFILE_WORDS (SV_PREVIEW_WORDS + 15u)
#define SV_CAPTURE_WORDS (SV_PROFILE_WORDS + 9u)
#define SV_TEST_BANK_SHIFT 2u
#define SV_TEST_BANKS 3u
#define SV_TEST_LCD_PAUSE 1u
#define SV_TEST_QUIET 2u
#define SV_LCD_RATE_MASK 0x30u
#define SV_LCD_5HZ 0x10u
#define SV_LCD_10HZ 0x20u
#define SV_LCD_UNSCHEDULED 0x40u
#define SV_LCD_SINGLE 0x80u
#define SV_TEST_LEASE_US 2000000u
typedef struct {
    /* Each single-slot mailbox stays immutable until acknowledged. */
    volatile uint32_t posted, consumed, displayed;
    volatile uint32_t request, captured;
    uint32_t camera_seq, camera_dropped, camera_us;
    uint8_t down[SV_BYTES], up[SV_BYTES];
    volatile uint32_t diag_request, diag_ready;
    uint32_t diag[SV_CAPTURE_WORDS];
    volatile uint32_t test_mode;
    uint32_t test_us;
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
