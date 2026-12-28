#ifndef SKY_CAMERA_FRAME_H
#define SKY_CAMERA_FRAME_H
#include "sky_mt9v03x.h"
#include <string.h>

/* MT9V034 datasheet Fig. 8 / Table 4. 4x column binning divides PIXCLK by
 * four. FV includes P1 = Q - 23 master clocks before the first active row. */
#define CAMERA_HBLANK 96u
#define FRAME_BYTES (SKY_CAMERA_WIDTH * SKY_CAMERA_HEIGHT)
#define RAW_STRIDE (SKY_CAMERA_WIDTH + CAMERA_HBLANK / 4u)
#define RAW_START ((CAMERA_HBLANK - 23u + 2u) / 4u)
#define RAW_BYTES (RAW_STRIDE * SKY_CAMERA_HEIGHT)
#define PADDED_STRIDE (SKY_CAMERA_WIDTH + 1u)

static inline uint8_t sky_camera_unpack(uint8_t *dst, const uint8_t *src, uint32_t count)
{
    /* Some camera adapters already gate the clock with line valid. */
    if (count == FRAME_BYTES)
    {
        memcpy(dst, src, FRAME_BYTES);
        return 1u;
    }
    unsigned stride = RAW_STRIDE, start = RAW_START;
    if (count == PADDED_STRIDE * SKY_CAMERA_HEIGHT)
    {
        /* P5 bench observation: 15120 clocks per frame. Assume one trailing
         * sample per row until the edge position is verified on the panel. */
        stride = PADDED_STRIDE;
        start = 0u;
    }
    else if (count != RAW_BYTES) { return 0u; }
    for (unsigned y = 0; y < SKY_CAMERA_HEIGHT; ++y)
    {
        memcpy(dst + y * SKY_CAMERA_WIDTH, src + start + y * stride, SKY_CAMERA_WIDTH);
    }
    return 1u;
}
#endif
