#include "code/estimator/sky_ground.h"
#include "code/estimator/sky_geo.h"
#include "code/common/sky_stamp.h"
#include <math.h>

#define RAD_PER_CDEG 0.0001745329252f

uint8_t sky_ground_init(sky_ground_t *g, int32_t lat_e7, int32_t lon_e7)
{
    *g = (sky_ground_t){ .status = SKY_GROUND_OFF };
    if (!sky_geo_lat_valid(lat_e7) || !sky_geo_lon_valid(lon_e7)) { return 0u; }
    g->lat_e7 = lat_e7;
    g->lon_e7 = lon_e7;
    g->configured = 1u;
    g->status = SKY_GROUND_WAIT_GPS;
    return 1u;
}

static int newer(uint32_t seq, uint32_t last)
{
    return seq != last && seq - last < 0x80000000u;
}

static sky_ground_status_t invalidate(sky_ground_t *g, sky_ground_status_t reason, uint32_t now)
{
    g->tracking = 0u;
    g->fused = (sky_fused_state_t){ .seq = g->fused.seq + 1u, .t_us = now };
    if (reason != SKY_GROUND_WAIT_GPS && reason != SKY_GROUND_LOST) {
        g->blocked = 1u;
        g->blocked_us = now;
    }
    return g->status = reason;
}

/* 轮速可比 IMU 慢。允许短时保持同一读数，禁止同序号改时间或回滚。 */
static int wheel_ok(sky_ground_t *g, const sky_wheel_obs_t *w, uint32_t now)
{
    if (!w || !w->valid || w->slip || w->speed_mm_s < 0 ||
        (uint32_t)w->speed_mm_s > SKY_GROUND_SPEED_MM_S ||
        !sky_fresh_ms(now, w->t_us, SKY_GROUND_WHEEL_MS)) { return 0; }
    if (g->wheel_seen) {
        if (w->seq == g->wheel_seq) {
            return w->t_us == g->wheel_us && w->speed_mm_s == g->wheel_mm_s;
        }
        if (!newer(w->seq, g->wheel_seq) || sky_age_us(w->t_us, g->wheel_us) >= 0x80000000u) {
            return 0;
        }
    }
    g->wheel_seen = 1u;
    g->wheel_seq = w->seq;
    g->wheel_us = w->t_us;
    g->wheel_mm_s = w->speed_mm_s;
    return 1;
}

static int correct(sky_ground_t *g, const sky_gps_t *gps, uint32_t t, uint32_t now,
                   float angle, float speed)
{
    if (!gps || gps->state != SKY_GPS_OK || !gps->fix.valid ||
        (g->gps_seen && (!newer(gps->seq, g->gps_seq) ||
                         sky_age_us(gps->t_sample_us, g->gps_us) >= 0x80000000u))) { return 0; }
    uint32_t delay = sky_age_us(t, gps->t_sample_us);
    if (delay >= 0x80000000u) { return 0; } /* 定位比本次航向更新，留到下一帧 */
    g->gps_seen = 1u;
    g->gps_seq = gps->seq;
    g->gps_us = gps->t_sample_us;
    sky_geo_t geo;
    if ((g->blocked && (gps->t_sample_us == g->blocked_us ||
                        sky_age_us(gps->t_sample_us, g->blocked_us) >= 0x80000000u)) ||
        !sky_fresh_ms(now, gps->t_sample_us, SKY_GROUND_GPS_MS) ||
        !sky_geo_to_target(g->lat_e7, g->lon_e7, gps->fix.lat_e7, gps->fix.lon_e7, &geo) ||
        geo.distance_mm > SKY_GROUND_FIELD_MM) {
        ++g->rejected;
        return 0;
    }

    /* 补偿本机收到定位至当前姿态之间的短延时，接收机内部延时尚未标定。 */
    float ds = speed * ((float)delay * 1.0e-6f);
    float east = (float)geo.east_mm + ds * sinf(angle);
    float north = (float)geo.north_mm + ds * cosf(angle);
    if (g->tracking) {
        float dx = east - g->east_mm, dy = north - g->north_mm;
        if (dx * dx + dy * dy > (float)(SKY_GROUND_RESIDUAL_MM * SKY_GROUND_RESIDUAL_MM)) {
            ++g->rejected;
            return 0;
        }
        g->east_mm += 0.25f * dx;
        g->north_mm += 0.25f * dy;
    } else {
        g->east_mm = east;
        g->north_mm = north;
    }
    g->last_fix_us = gps->t_sample_us;
    g->tracking = 1u;
    g->blocked = 0u;
    ++g->corrections;
    return 1;
}

static int32_t rounded(float mm)
{
    return (int32_t)(mm + (mm < 0.0f ? -0.5f : 0.5f));
}

sky_ground_status_t sky_ground_update(sky_ground_t *g, const sky_ground_input_t *in, uint32_t now)
{
    if (!g->configured) { return SKY_GROUND_OFF; }
    if (in->grounded != 1u) { return invalidate(g, SKY_GROUND_NO_CONTACT, now); }
    const sky_heading_t *h = in->heading;
    if (!h || !h->valid || (h->state != SKY_HEADING_FUSED && h->state != SKY_HEADING_COAST) ||
        h->heading_cdeg >= 36000u || !sky_fresh_ms(now, h->t_sample_us, SKY_AGE_CONTROL_MS)) {
        return invalidate(g, SKY_GROUND_NO_HEADING, now);
    }
    if (!wheel_ok(g, in->wheel, now)) { return invalidate(g, SKY_GROUND_NO_WHEEL, now); }
    uint32_t t = h->t_sample_us;
    float angle = (float)h->heading_cdeg * RAD_PER_CDEG;
    float speed = (float)in->wheel->speed_mm_s;
    if (g->tracking) {
        uint32_t dt = sky_age_us(t, g->fused.t_us);
        if (!dt && g->heading_seq == h->seq && g->yaw_ref == h->yaw_ref &&
            g->heading_cdeg == h->heading_cdeg) {
            if (!sky_fresh_ms(now, g->last_fix_us, SKY_GROUND_COAST_MS)) {
                return invalidate(g, SKY_GROUND_LOST, now);
            }
            return g->status;
        }
        if (g->yaw_ref != h->yaw_ref || !newer(h->seq, g->heading_seq) || !dt ||
            dt > SKY_AGE_CONTROL_MS * 1000u) {
            return invalidate(g, SKY_GROUND_NO_HEADING, now);
        }
        /* 两帧航向走最短弧。浮点累加后再取整，避免低速每帧不足 1 mm 时丢里程。 */
        int32_t turn = (int32_t)h->heading_cdeg - g->heading_cdeg;
        if (turn > 18000) { turn -= 36000; }
        if (turn < -18000) { turn += 36000; }
        float mid = ((float)g->heading_cdeg + 0.5f * (float)turn) * RAD_PER_CDEG;
        float ds = speed * ((float)dt * 1.0e-6f);
        g->east_mm += ds * sinf(mid);
        g->north_mm += ds * cosf(mid);
    }
    int fixed = correct(g, in->gps, t, now, angle, speed);
    if (!g->tracking) {
        return invalidate(g, g->status == SKY_GROUND_LOST ? SKY_GROUND_LOST : SKY_GROUND_WAIT_GPS, now);
    }
    if (!sky_fresh_ms(now, g->last_fix_us, SKY_GROUND_COAST_MS) ||
        fabsf(g->east_mm) > SKY_GROUND_FIELD_MM || fabsf(g->north_mm) > SKY_GROUND_FIELD_MM) {
        return invalidate(g, SKY_GROUND_LOST, now);
    }
    g->yaw_ref = h->yaw_ref;
    g->heading_seq = h->seq;
    g->heading_cdeg = h->heading_cdeg;
    g->fused = (sky_fused_state_t){
        .seq = g->fused.seq + 1u, .t_us = t,
        .valid_mask = SKY_VALID_POS | SKY_VALID_HEADING | SKY_VALID_SPEED,
        .x_mm = rounded(g->east_mm), .y_mm = rounded(g->north_mm),
        .heading_mrad = rounded(angle * 1000.0f), .v_mm_s = in->wheel->speed_mm_s
    };
    return g->status = fixed ? SKY_GROUND_FIX : SKY_GROUND_PREDICT;
}
