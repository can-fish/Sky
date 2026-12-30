#ifndef SKY_CAMERA_DIAG_H
#define SKY_CAMERA_DIAG_H
#include "code/bsp/sky_mt9v03x.h"
#include "code/common/sky_vision.h"
#include "code/common/sky_display.h"
#include "code/bsp/sky_st7789.h"

/* CPU1 services this independently of LCD refresh and image availability.
 * CPU2 leaves the slot untouched until publication and consumes it before
 * issuing the next request. No UART or waiting in the capture path. */
#if SKY_CAMERA_MODE == 2
static inline uint8_t sky_camera_diag_poll(uint32_t now, uint32_t loops)
{
    sky_images_t *m=&g_sky_images;
    static uint8_t active;
    static uint32_t renewed;
    if (active && (now-renewed>=SV_TEST_LEASE_US || !m->test_mode)) {
        active=0;
        g_sky_camera_stats.requested_bank=0;
    }
    if (m->diag_request==m->diag_ready) { return active; }
    uint32_t request=sky_load_acquire(&m->diag_request);
    /* Only commands 18..20 renew the lease. Stale requests cannot restart a test. */
    uint32_t mode=sky_load_acquire(&m->test_mode);
    if (mode && now-m->test_us<SV_TEST_LEASE_US) {
        renewed=m->test_us;
        active=(uint8_t)mode;
    } else { active=0; }
    g_sky_camera_stats.requested_bank=(active & 0x0fu) >> SV_TEST_BANK_SHIFT;
    const sky_camera_stats_t *s=&g_sky_camera_stats;
    uint32_t *p=m->diag;
    p[0]=1u; p[1]=now; p[2]=g_sky_camera.status; p[3]=g_sky_camera.chip_id;
    p[4]=g_sky_camera.seq; p[5]=g_sky_camera.dropped;
    p[6]=g_sky_camera.t_capture_us; p[7]=g_sky_camera.raw_count;
    p[8]=s->timeout_low; p[9]=s->timeout_high; p[10]=s->dma_lost;
    p[11]=s->counter; p[12]=s->length; p[13]=s->lost_events;
    p[14]=s->streak; p[15]=s->max_streak; p[16]=s->max_gap_us;
    p[17]=s->last_good_raw; p[18]=s->bad_us; p[19]=s->bad_raw;
    p[20]=s->bad_remaining; p[21]=s->bad_flags; p[22]=s->bad_elapsed_us;
    p[23]=s->short_one; p[24]=s->long_one;
    p[25]=active;
#if SKY_TFT_ENABLED
    p[26]=g_sky_lcd_frames; p[27]=g_sky_lcd_errors;
#else
    p[26]=p[27]=0;
#endif
    p[28]=loops;
    p[29]=s->last_dma_base; p[30]=s->read_mode_ab;
    p[31]=s->pixel_control; p[32]=s->hblank_ab;
    p[33]=s->fv_period_us; p[34]=s->fv_high_us; p[35]=s->deferred_lines;
#if SKY_TFT_ENABLED
    p[36]=g_sky_preview_stats.live; p[37]=g_sky_preview_stats.held;
    p[38]=g_sky_preview_stats.expired; p[39]=g_sky_preview_stats.missing;
    p[40]=g_sky_preview_stats.last_seq; p[41]=g_sky_preview_stats.last_age_us;
#else
    for (unsigned i=36;i<42;++i) { p[i]=0; }
#endif
    p[42]=s->timing_valid; p[43]=s->vblank_ab; p[44]=s->coarse_ab;
    p[45]=s->fine_ab; p[46]=s->aec_limits; p[47]=s->auto_control;
    p[48]=s->fv_rises;
#if SKY_TFT_ENABLED
    const sky_preview_stats_t *v=&g_sky_preview_stats;
    p[49]=v->scans; p[50]=v->scan_seq; p[51]=v->scan_work_us;
    p[52]=v->scan_elapsed_us; p[53]=v->scan_age_us;
    p[54]=v->max_work_us; p[55]=v->max_elapsed_us; p[56]=v->max_age_us;
#else
    for (unsigned i=49;i<SV_PROFILE_WORDS;++i) { p[i]=0; }
#endif
    p[57]=s->timing_mask; p[58]=s->timing_retried;
    p[59]=s->trl_at_end; p[60]=s->trl_drain; p[61]=s->trl_stop;
    p[62]=s->trl_short_one; p[63]=s->src_overrun;
    p[64]=s->drain_busy; p[65]=s->drain_timeout;
    sky_store_release(&m->diag_ready,request);
    return active;
}
#endif
#endif
