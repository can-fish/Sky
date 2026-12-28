#include "code/actuator/sky_bldc_feedback.h"
#include "code/bsp/sky_speed_capture.h"
#include "code/common/sky_stamp.h"
#include "../../../Common/protocol/sky_driver_diag.h"

/* V0.4 台架判据，待用独立测速标定。TC264 正常 SPDOUT 是 50% 占空比。 */
#define FB_MAX_AGE_MS   20u
#define FB_MIN_HZ       50u
#define FB_MAX_HZ       100000u

static void invalidate(sky_bldc_feedback_t *fb, sky_feedback_state_t state)
{
    fb->state = state;
    fb->valid = 0u;
    fb->direction = SKY_DIR_UNKNOWN;
    fb->frequency_hz = 0u;
    fb->rpm = 0u;
}

void sky_bldc_feedback_init(sky_bldc_feedback_t *fb)
{
    *fb = (sky_bldc_feedback_t){ .clock_hz = sky_speed_capture_init() };
    fb->state = fb->clock_hz ? SKY_FB_WAIT : SKY_FB_OFF;
}

void sky_bldc_feedback_poll(sky_bldc_feedback_t *fb, uint32_t now_us, uint32_t periods)
{
    if (!fb->clock_hz || !periods)
    {
        return;
    }

    sky_speed_capture_t raw = sky_speed_capture_read();
    fb->loss = SKY_LOSS_NONE;
    if (periods>1u || !sky_fresh_ms(now_us,fb->diag_us,15u))
    {
        fb->driver_diag=fb->diag_candidate=0;
    }
    if (periods > 1u)
    {
        /* 调度漏采后无法确认寄存器里的样本年龄。读出并丢弃，等后续新周期。 */
        fb->loss = SKY_LOSS_GAP;
        invalidate(fb, SKY_FB_GAP);
        return;
    }
    if (fb->state == SKY_FB_OK || fb->state == SKY_FB_SYNC)
    {
        if (!sky_fresh_ms(now_us, fb->t_sample_us, FB_MAX_AGE_MS))
        {
            fb->loss = SKY_LOSS_STALE;
            invalidate(fb, SKY_FB_STALE);
        }
        else if (raw.dir_high != fb->last_dir_high)
        {
            fb->loss = SKY_LOSS_DIR;
            invalidate(fb, SKY_FB_WAIT);
        }
    }

    if (raw.status == SKY_CAPTURE_NONE)
    {
        return; /* 没有 NEWVAL 时绝不刷新采样时间 */
    }

    uint32_t ticks = raw.period_ticks;
    uint8_t code=raw.status==SKY_CAPTURE_NEW ?
        driver_diag_decode(fb->clock_hz,ticks,raw.high_ticks) : 0u;
    if (code)
    {
        /* Two matching captures, never renew a speed sample with a status pulse. */
        fb->loss = SKY_LOSS_STATUS;
        invalidate(fb,SKY_FB_WAIT);
        fb->driver_diag=(code==fb->diag_candidate) ? code : 0u;
        fb->diag_candidate=code;
        fb->diag_us=now_us;
        return;
    }
    fb->driver_diag=fb->diag_candidate=0;
    if (raw.status != SKY_CAPTURE_NEW || !ticks || ticks > 0xFFFFFFu ||
        raw.high_ticks >= ticks || raw.high_ticks * 10u < ticks * 4u ||
        raw.high_ticks * 10u > ticks * 6u)
    {
        fb->loss = raw.status == SKY_CAPTURE_NEW ? SKY_LOSS_WIDTH : SKY_LOSS_CAPTURE;
        invalidate(fb, SKY_FB_BAD);
        return;
    }
    uint32_t hz = (fb->clock_hz + ticks / 2u) / ticks;
    if (hz < FB_MIN_HZ || hz > FB_MAX_HZ)
    {
        fb->loss = SKY_LOSS_FREQ;
        invalidate(fb, SKY_FB_BAD);
        return;
    }

    ++fb->seq;
    fb->t_sample_us = now_us;
    fb->last_dir_high = raw.dir_high;
    if (fb->state != SKY_FB_SYNC && fb->state != SKY_FB_OK)
    {
        /* 启动、换向或失效恢复后，需要两次同方向的合格捕获。 */
        invalidate(fb, SKY_FB_SYNC);
        return;
    }

    /* TC264 motor_speed_out() 输出 abs(motor_speed * 19 / 20) Hz。
     * 方向枚举 REVERSE=0、FORWARD=1。实际车轮前进方向须按安装标定。 */
    fb->frequency_hz = hz;
    fb->rpm = (hz * 20u + 9u) / 19u;
    fb->direction = raw.dir_high ? SKY_DIR_FORWARD : SKY_DIR_REVERSE;
    fb->state = SKY_FB_OK;
    fb->valid = 1u;
}
