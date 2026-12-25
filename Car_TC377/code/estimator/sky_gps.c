#include "code/estimator/sky_gps.h"
#include "code/services/sky_periodic.h"

#define DAY_MS 86400000u

void sky_gps_init(sky_gps_t *gps, uint32_t now_us)
{
    *gps = (sky_gps_t){ .poll_base_us = now_us, .fix = { .utc_ms = SKY_GPS_NO_TIME } };
    gps->state = sky_tau1201_port_init() ? SKY_GPS_WAIT : SKY_GPS_OFF;
}

static void invalidate(sky_gps_t *gps, sky_gps_state_t state)
{
    /* 保留 UTC 以拒绝重复播放的旧定位，清除所有可消费的测量值。 */
    gps->fix = (sky_gps_fix_t){ .utc_ms = gps->fix.utc_ms };
    gps->have_gga = gps->have_rmc = 0u;
    gps->state = state;
}

static void accept(sky_gps_t *gps, const sky_gps_fix_t *in, sky_nmea_t type, uint32_t now_us)
{
    uint32_t last = gps->fix.utc_ms;
    uint8_t timed = in->utc_ms != SKY_GPS_NO_TIME;
    uint8_t same = timed && last == in->utc_ms;
    if (timed && last != SKY_GPS_NO_TIME && !same &&
        sky_fresh_ms(now_us, gps->t_sample_us, SKY_GPS_TIMEOUT_MS))
    {
        /* UTC 零点自然回绕。新鲜窗口内迟到的上一组语句不得回滚当前定位。 */
        uint32_t delta = (in->utc_ms + DAY_MS - last) % DAY_MS;
        if (delta >= DAY_MS / 2u) { return; }
    }
    if (!in->valid)
    {
        invalidate(gps, SKY_GPS_NOFIX);
        if (timed) { gps->fix.utc_ms = in->utc_ms; }
        if (!same) { gps->t_sample_us = now_us; }
        return;
    }
    if (same)
    {
        /* 同一时刻若有明确失效、超龄或串口故障，等待下一个 UTC。
         * 两种语句可任意顺序到达，同类重复帧不更新采样时间。 */
        if (!gps->fix.valid) { return; }
        if (type == SKY_NMEA_GGA && !gps->have_gga)
        {
            gps->fix.quality = in->quality;
            gps->fix.satellites = in->satellites;
            gps->have_gga = 1u;
        }
        else if (type == SKY_NMEA_RMC && !gps->have_rmc)
        {
            uint8_t quality = gps->fix.quality, satellites = gps->fix.satellites;
            gps->fix = *in;
            gps->fix.quality = quality;
            gps->fix.satellites = satellites;
            gps->have_rmc = 1u;
        }
        return;
    }
    gps->fix = *in;
    gps->have_gga = type == SKY_NMEA_GGA;
    gps->have_rmc = type == SKY_NMEA_RMC;
    gps->t_sample_us = now_us;
    ++gps->seq;
    gps->state = SKY_GPS_OK;
}

void sky_gps_poll(sky_gps_t *gps, uint32_t now_us)
{
    if (gps->state == SKY_GPS_OFF ||
        !sky_periodic_take(&gps->poll_base_us, now_us, SKY_GPS_POLL_US)) { return; }
    if ((gps->state == SKY_GPS_OK || gps->state == SKY_GPS_NOFIX) &&
        !sky_fresh_ms(now_us, gps->t_sample_us, SKY_GPS_TIMEOUT_MS))
    {
        invalidate(gps, SKY_GPS_STALE);
    }

    uint8_t data[SKY_GPS_FIFO_BYTES];
    int count = sky_tau1201_port_read(data);
    if (count < 0 || count > (int)sizeof(data))
    {
        ++gps->io_errors;
        gps->rx.used = 0u;
        invalidate(gps, SKY_GPS_IO);
        return;
    }
    gps->rx_bytes += (uint32_t)count;
    for (int i = 0; i < count; ++i)
    {
        sky_gps_fix_t candidate;
        sky_nmea_t type = sky_tau1201_feed(&gps->rx, data[i], now_us, &candidate);
        if (type == SKY_NMEA_BAD)
        {
            ++gps->bad_frames;
            /* 孤立坏帧不续期，最后一份合格数据仍受超时限制。 */
            if (gps->state == SKY_GPS_WAIT) { gps->state = SKY_GPS_BAD; }
        }
        else if (type == SKY_NMEA_GGA || type == SKY_NMEA_RMC)
        {
            accept(gps, &candidate, type, now_us);
        }
    }
}
