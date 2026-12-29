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

/* Maximum 14-bit TREL. Both 15040 and 15120 end before the first reload.
 * Continuous mode still accepts 16960. A 32768-byte ring wrap shifts
 * TCOUNT by two, so a wrapped DADR alone cannot pass the check. */
#define SKY_CAMERA_DMA_PERIOD 16383u
static inline uint8_t sky_camera_count_matches(uint32_t captured, uint32_t remaining)
{
    return remaining == SKY_CAMERA_DMA_PERIOD - captured % SKY_CAMERA_DMA_PERIOD;
}

/* Called once per completed attempt, after the existing acceptance checks.
 * Flags retain overlapping evidence even though primary counts are exclusive. */
static inline void sky_camera_record(sky_camera_stats_t *s, uint32_t now,
    uint32_t previous, uint32_t seq, uint32_t raw, uint32_t remaining,
    uint32_t elapsed, uint8_t frame_end, uint8_t fv, uint8_t lost, uint8_t consistent,
    uint8_t accepted)
{
    if (accepted) {
        if (seq && now-previous > s->max_gap_us) { s->max_gap_us=now-previous; }
        s->last_good_raw=raw;
        s->streak=0;
        return;
    }
    uint32_t flags=(!frame_end ? 1u : 0u) | (lost ? 2u : 0u) |
        (!consistent ? 4u : 0u) | (fv ? 16u : 0u);
    if (raw!=FRAME_BYTES && raw!=PADDED_STRIDE*SKY_CAMERA_HEIGHT && raw!=RAW_BYTES) {
        flags|=8u;
    }
    if (lost) { ++s->lost_events; }
    if (!frame_end) {
        if (fv) { ++s->timeout_high; }
        else { ++s->timeout_low; }
    } else if (lost) { ++s->dma_lost; }
    else if (!consistent) { ++s->counter; }
    else {
        ++s->length;
        if (raw+1u==s->last_good_raw) { ++s->short_one; }
        if (s->last_good_raw && raw==s->last_good_raw+1u) { ++s->long_one; }
    }
    if (++s->streak > s->max_streak) { s->max_streak=s->streak; }
    s->bad_us=now;
    s->bad_raw=raw;
    s->bad_remaining=remaining;
    s->bad_flags=flags;
    s->bad_elapsed_us=elapsed;
}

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
