#ifndef SKY_MT9V03X_H
#define SKY_MT9V03X_H

#include <stdint.h>

/* 0 off; 1 read chip ID on I2C; 2 configure MT9V034 and capture using P5 FV and PCLK. */
#ifndef SKY_CAMERA_MODE
#define SKY_CAMERA_MODE 2
#endif
#if SKY_CAMERA_MODE < 0 || SKY_CAMERA_MODE > 2
#error "Select camera mode 0, 1 or 2"
#endif

#define SKY_CAMERA_WIDTH  188u
#define SKY_CAMERA_HEIGHT 80u

typedef enum {
    SKY_CAMERA_OFF, SKY_CAMERA_BUS_BUSY, SKY_CAMERA_NO_ACK, SKY_CAMERA_PROBED,
    SKY_CAMERA_UNSUPPORTED, SKY_CAMERA_CONFIG_ERROR, SKY_CAMERA_NO_FRAME,
    SKY_CAMERA_BAD_FRAME, SKY_CAMERA_FRAME_READY
} sky_camera_status_t;

typedef struct {
    uint32_t seq, t_capture_us, dropped;
    uint16_t chip_id, pixel_count;
    uint8_t address_7bit, status, latest_slot, request_lost;
    uint16_t raw_count;
} sky_camera_diagnostics_t;

/* CPU1 only. The five primary failure counts sum to dropped. */
typedef struct {
    uint32_t timeout_low, timeout_high, dma_lost, counter, length;
    uint32_t lost_events, streak, max_streak, max_gap_us, last_good_raw;
    uint32_t bad_us, bad_raw, bad_remaining, bad_flags, bad_elapsed_us;
    uint32_t short_one, long_one;
    /* CPU1 selects at arm time. Report the hardware DADR ring of the last
     * completed attempt, not the requested target. */
    uint32_t requested_bank, last_dma_base;
    uint32_t read_mode_ab, pixel_control, hblank_ab;
    /* At startup only. Low/high halves are context A/B, or min/max. */
    uint32_t vblank_ab, coarse_ab, fine_ab, aec_limits, auto_control;
    uint32_t timing_mask, timing_retried;
    uint8_t timing_valid;
    /* First observed TRL per attempt, plus independent overlapping evidence. */
    uint32_t trl_at_end, trl_drain, trl_stop, trl_short_one;
    uint32_t src_overrun, drain_busy, drain_timeout;
    uint32_t fv_rise_us, fv_period_us, fv_high_us, deferred_lines;
    uint32_t fv_rises;
    uint8_t fv_high, have_rise, lcd_hold;
} sky_camera_stats_t;

/* CPU1 samples FV in the same poll that services DMA. Reserve a short
 * margin before the next expected edge. A stopped or disconnected camera
 * must never keep the LCD (including the drive status) frozen. */
static inline void sky_camera_window(sky_camera_stats_t *s,uint32_t now,uint8_t fv)
{
    uint32_t age=now-s->fv_rise_us;
    if (fv!=s->fv_high) {
        s->fv_high=fv;
        if (fv) {
            ++s->fv_rises;
            s->fv_period_us=s->have_rise ? age : 0u;
            s->fv_rise_us=now;
            s->have_rise=1u;
            age=0;
        } else { s->fv_high_us=age; }
    }
    uint32_t period=s->fv_period_us;
    s->lcd_hold=fv ? age<30000u :
        (period>=4000u && period<100000u && age>=period-150u && age<period+150u);
}

#if SKY_CAMERA_MODE
extern volatile sky_camera_diagnostics_t g_sky_camera;
void sky_mt9v03x_init(void);
#endif

#if SKY_CAMERA_MODE == 2
extern sky_camera_stats_t g_sky_camera_stats;
/* CPU1 only. A published slot remains intact until a newer complete frame is published. */
extern uint8_t g_sky_camera_pixels[2][SKY_CAMERA_WIDTH * SKY_CAMERA_HEIGHT + 1u];
uint8_t sky_mt9v03x_poll(void);
uint8_t sky_mt9v03x_poll_at(uint32_t now);
uint32_t sky_camera_clock_us(void);
#endif

#endif
