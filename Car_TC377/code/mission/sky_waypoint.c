#include "code/mission/sky_waypoint.h"
#include "code/mission/sky_waypoint_config.h"
#include "code/common/sky_stamp.h"

static uint8_t awaiting_fix(sky_wp_state_t state)
{
    return state == SKY_WP_WAIT_HEADING || state == SKY_WP_NAVIGATING ||
           state == SKY_WP_ARRIVE_CHECK;
}

static sky_wp_state_t idle_state(const sky_waypoint_t *wp)
{
    if (!wp->enabled) { return SKY_WP_OFF; }
    return wp->target.valid ? SKY_WP_WAIT_GPS : SKY_WP_WAIT_TARGET;
}

static void settle(sky_waypoint_t *wp, sky_wp_state_t state, sky_wp_reason_t reason)
{
    wp->state = state;
    wp->reason = reason;
}

/* 丢弃本次导航的过程记录。目标与使能保留，定位仍有效时由后续解算决定能否发车。 */
static void release(sky_waypoint_t *wp)
{
    wp->geo = (sky_geo_t){0};
    wp->valid = 0u;
    wp->arrive_count = 0u;
    wp->arrived = 0u;
    wp->solve_pending = 1u;
    wp->target_fresh = 0u;
}

static void publish(sky_waypoint_t *wp)
{
    /* 导航关闭时不限制发车和自动转向，保持独立航向闭环与手动驾驶的原有行为。 */
    wp->ready = wp->state == SKY_WP_OFF || (wp->valid && wp->state == SKY_WP_READY);
    wp->auto_allowed = wp->state == SKY_WP_WAIT_HEADING || wp->state == SKY_WP_NAVIGATING ||
                       wp->state == SKY_WP_OFF;
    wp->stop_request = wp->state == SKY_WP_INVALID || wp->state == SKY_WP_ARRIVE_CHECK ||
                       wp->state == SKY_WP_ARRIVED;
}

/* 导航锁存航向闭环退出的原因，停车后由 S2 确认。 */
static sky_wp_reason_t heading_cause(sky_hctrl_reason_t reason)
{
    switch (reason)
    {
        case SKY_HCTRL_IMU_LOST: return SKY_WP_REASON_IMU_LOST;
        case SKY_HCTRL_NO_HEADING: return SKY_WP_REASON_NO_HEADING;
        case SKY_HCTRL_COAST_TIMEOUT: return SKY_WP_REASON_COAST_TIMEOUT;
        case SKY_HCTRL_LOW_SPEED: return SKY_WP_REASON_LOW_SPEED;
        case SKY_HCTRL_LARGE_ERROR: return SKY_WP_REASON_LARGE_ERROR;
        default: return SKY_WP_REASON_HEADING_LOST;
    }
}

/* 由最新定位解算距离与方位角。目标重合或超出导航范围时不提供方位角。 */
static void solve(sky_waypoint_t *wp, int32_t lat_e7, int32_t lon_e7, uint32_t now_us)
{
    wp->solve_us = now_us;
    wp->fix_lat_e7 = lat_e7;
    wp->fix_lon_e7 = lon_e7;
    ++wp->solutions;
    wp->valid = sky_geo_to_target(lat_e7, lon_e7, wp->target.lat_e7, wp->target.lon_e7, &wp->geo) &&
                wp->geo.distance_mm <= SKY_WP_MAX_DISTANCE_MM;
    /* 已在到达半径内时方位角随定位抖动，不再作为跟踪目标。 */
    wp->target_fresh = wp->valid && wp->geo.bearing_valid &&
                       wp->geo.distance_mm > SKY_WP_ARRIVE_RADIUS_MM;
}

/* 目标被更换或清除时丢弃过程记录。行驶中更换目标须停车并重新授权。 */
static void rearm(sky_waypoint_t *wp, sky_wp_reason_t idle_reason)
{
    release(wp);
    /* 即便在停车前连续下发多个目标，也不能替代 S2 的确认。 */
    if (wp->state == SKY_WP_INVALID) { return; }
    if (awaiting_fix(wp->state) || wp->state == SKY_WP_ARRIVED)
    {
        settle(wp, SKY_WP_INVALID, SKY_WP_REASON_TARGET_CLEARED);
    }
    else
    {
        settle(wp, idle_state(wp), wp->enabled ? idle_reason : SKY_WP_REASON_DISABLED);
    }
}

void sky_waypoint_init(sky_waypoint_t *wp, uint32_t now_us)
{
    *wp = (sky_waypoint_t){ .enabled = SKY_WP_ENABLED, .solve_us = now_us - SKY_WP_PERIOD_US };
    if (SKY_WP_TARGET_VALID)
    {
        sky_waypoint_set_target(wp, SKY_WP_TARGET_LAT_E7, SKY_WP_TARGET_LON_E7);
    }
    sky_waypoint_reset(wp);
}

void sky_waypoint_reset(sky_waypoint_t *wp)
{
    release(wp);
    settle(wp, idle_state(wp), !wp->enabled ? SKY_WP_REASON_DISABLED
                                            : (wp->target.valid ? SKY_WP_REASON_NO_GPS : SKY_WP_REASON_NO_TARGET));
    publish(wp);
}

uint8_t sky_waypoint_set_target(sky_waypoint_t *wp, int32_t lat_e7, int32_t lon_e7)
{
    if (!sky_geo_lat_valid(lat_e7) || !sky_geo_lon_valid(lon_e7))
    {
        return 0u;
    }
    if (wp->target.valid && wp->target.lat_e7 == lat_e7 && wp->target.lon_e7 == lon_e7)
    {
        return 1u;
    }
    wp->target.lat_e7 = lat_e7;
    wp->target.lon_e7 = lon_e7;
    wp->target.valid = 1u;
    wp->seen = wp->target;
    rearm(wp, SKY_WP_REASON_NO_GPS);
    publish(wp);
    return 1u;
}

void sky_waypoint_clear_target(sky_waypoint_t *wp)
{
    wp->target = (sky_waypoint_target_t){0};
    wp->seen = wp->target;
    rearm(wp, SKY_WP_REASON_NO_TARGET);
    publish(wp);
}

void sky_waypoint_update(sky_waypoint_t *wp, const sky_wp_input_t *in, uint32_t now_us)
{
    const sky_gps_t *gps = in->gps;
    wp->target_fresh = 0u;

    if (!wp->enabled)
    {
        if (wp->state != SKY_WP_OFF)
        {
            release(wp);
            settle(wp, SKY_WP_OFF, SKY_WP_REASON_DISABLED);
        }
        publish(wp);
        return;
    }
    if (wp->state == SKY_WP_OFF)
    {
        sky_waypoint_reset(wp);
    }

    /* 接口或调试器改写目标时整体重新接收，越界坐标视为无目标。 */
    if (wp->seen.valid != wp->target.valid || wp->seen.lat_e7 != wp->target.lat_e7 ||
        wp->seen.lon_e7 != wp->target.lon_e7)
    {
        if (!sky_geo_lat_valid(wp->target.lat_e7) || !sky_geo_lon_valid(wp->target.lon_e7))
        {
            wp->target.valid = 0u;
        }
        wp->seen = wp->target;
        rearm(wp, wp->target.valid ? SKY_WP_REASON_NO_GPS : SKY_WP_REASON_NO_TARGET);
    }

    uint8_t fix_ok = gps->state == SKY_GPS_OK && gps->fix.valid &&
                     sky_fresh_ms(now_us, gps->t_sample_us, SKY_GPS_TIMEOUT_MS);
    if (!fix_ok)
    {
        wp->valid = 0u;
        wp->geo = (sky_geo_t){0};
        if (wp->state == SKY_WP_WAIT_GPS || wp->state == SKY_WP_READY)
        {
            settle(wp, SKY_WP_WAIT_GPS, SKY_WP_REASON_NO_GPS);
        }
        else if (awaiting_fix(wp->state))
        {
            /* 行驶、起步或确认期间定位失效，不再继续执行旧目标。 */
            settle(wp, SKY_WP_INVALID, SKY_WP_REASON_GPS_LOST);
        }
    }
    /* 同一序号的定位只消费一次，主循环重复读取不刷新目标有效期。 */
    if (fix_ok && gps->seq != wp->gps_seq)
    {
        wp->gps_seq = gps->seq;
        wp->solve_pending = 1u;
    }

    if (wp->solve_pending && fix_ok && wp->target.valid &&
        sky_age_us(now_us, wp->solve_us) >= SKY_WP_PERIOD_US)
    {
        wp->solve_pending = 0u;
        solve(wp, gps->fix.lat_e7, gps->fix.lon_e7, now_us);

        if (!wp->valid)
        {
            if (awaiting_fix(wp->state)) { settle(wp, SKY_WP_INVALID, SKY_WP_REASON_TOO_FAR); }
            else if (wp->state != SKY_WP_ARRIVED && wp->state != SKY_WP_INVALID)
            {
                settle(wp, SKY_WP_WAIT_TARGET, SKY_WP_REASON_TOO_FAR);
            }
        }
        else if (wp->geo.distance_mm <= SKY_WP_ARRIVE_RADIUS_MM)
        {
            /* 首次进入到达半径即停车，随后按独立定位计数确认。 */
            if (wp->state == SKY_WP_WAIT_GPS || wp->state == SKY_WP_READY || wp->state == SKY_WP_WAIT_TARGET ||
                wp->state == SKY_WP_WAIT_HEADING || wp->state == SKY_WP_NAVIGATING)
            {
                wp->arrive_count = 1u;
                settle(wp, SKY_WP_ARRIVE_CHECK, SKY_WP_REASON_ARRIVING);
            }
            else if (wp->state == SKY_WP_ARRIVE_CHECK && wp->arrive_count < 255u)
            {
                ++wp->arrive_count;
            }
            if (wp->state == SKY_WP_ARRIVE_CHECK && wp->arrive_count >= SKY_WP_CONFIRM_COUNT)
            {
                wp->arrived = 1u;
                settle(wp, SKY_WP_ARRIVED, SKY_WP_REASON_ARRIVED);
            }
        }
        else if (wp->state == SKY_WP_ARRIVE_CHECK && wp->geo.distance_mm <= SKY_WP_EXIT_RADIUS_MM)
        {
            /* 退出半径内保持停车，离开到达半径的定位不计入连续确认。 */
            wp->arrive_count = 0u;
        }
        else if (wp->state == SKY_WP_ARRIVE_CHECK)
        {
            wp->arrive_count = 0u;
            settle(wp, SKY_WP_INVALID, SKY_WP_REASON_LEFT_ZONE);
        }
        if (wp->valid && (wp->state == SKY_WP_WAIT_GPS ||
                          (wp->state == SKY_WP_WAIT_TARGET && wp->reason == SKY_WP_REASON_TOO_FAR)))
        {
            settle(wp, SKY_WP_READY, SKY_WP_REASON_WAIT_START);
        }

        if (wp->state == SKY_WP_WAIT_HEADING)
        {
            /* 起步阶段只允许直行一小段，航向仍未建立时不再继续远离起步点。 */
            sky_geo_t moved;
            sky_geo_to_target(wp->fix_lat_e7, wp->fix_lon_e7, wp->start_lat_e7, wp->start_lon_e7, &moved);
            if (moved.distance_mm > SKY_WP_START_MAX_TRAVEL_MM)
            {
                settle(wp, SKY_WP_INVALID, SKY_WP_REASON_START_TRAVEL);
            }
        }
    }

    if (wp->state == SKY_WP_READY && in->running)
    {
        wp->start_us = now_us;
        wp->start_lat_e7 = wp->fix_lat_e7;
        wp->start_lon_e7 = wp->fix_lon_e7;
        settle(wp, SKY_WP_WAIT_HEADING, SKY_WP_REASON_WAIT_HEADING);
    }
    else if ((wp->state == SKY_WP_WAIT_HEADING || wp->state == SKY_WP_NAVIGATING) && !in->running)
    {
        /* S2 停车或故障终止本次行驶，不锁存，条件仍满足时等待再次发车。 */
        if (wp->valid && wp->geo.distance_mm <= SKY_WP_ARRIVE_RADIUS_MM)
        {
            wp->arrive_count = 0u;
            settle(wp, SKY_WP_ARRIVE_CHECK, SKY_WP_REASON_ARRIVING);
        }
        else if (fix_ok && wp->valid)
        {
            settle(wp, SKY_WP_READY, SKY_WP_REASON_WAIT_START);
        }
        else
        {
            settle(wp, SKY_WP_WAIT_GPS, SKY_WP_REASON_NO_GPS);
        }
    }

    if (wp->state == SKY_WP_WAIT_HEADING || wp->state == SKY_WP_NAVIGATING)
    {
        if (in->ctrl_state == SKY_HCTRL_INVALID)
        {
            /* 航向闭环已撤销自动转向，原因沿用其退出原因并停车。 */
            settle(wp, SKY_WP_INVALID, heading_cause(in->ctrl_reason));
        }
        else if (wp->state == SKY_WP_WAIT_HEADING)
        {
            if (sky_age_us(now_us, wp->start_us) >= SKY_WP_START_TIMEOUT_MS * 1000u)
            {
                settle(wp, SKY_WP_INVALID, SKY_WP_REASON_START_TIMEOUT);
            }
            else if (in->ctrl_state == SKY_HCTRL_AUTO)
            {
                settle(wp, SKY_WP_NAVIGATING, in->manual ? SKY_WP_REASON_MANUAL : SKY_WP_REASON_NONE);
            }
        }
        else if (in->manual || in->ctrl_state == SKY_HCTRL_AUTO)
        {
            wp->reason = in->manual ? SKY_WP_REASON_MANUAL : SKY_WP_REASON_NONE;
        }
        else
        {
            /* 手动松开后须重新满足接管条件。只有位置、迟迟没有可用航向时也要停车。 */
            if (wp->reason != SKY_WP_REASON_WAIT_HEADING)
            {
                wp->resume_us = now_us;
                wp->reason = SKY_WP_REASON_WAIT_HEADING;
            }
            if (in->ctrl_reason == SKY_HCTRL_IMU_LOST || in->ctrl_reason == SKY_HCTRL_COAST_TIMEOUT ||
                in->ctrl_reason == SKY_HCTRL_LOW_SPEED)
            {
                settle(wp, SKY_WP_INVALID, heading_cause(in->ctrl_reason));
            }
            else if (sky_age_us(now_us, wp->resume_us) >= SKY_HCTRL_COAST_MS * 1000u)
            {
                settle(wp, SKY_WP_INVALID, SKY_WP_REASON_NO_HEADING);
            }
        }
    }
    if (wp->state != SKY_WP_READY && wp->state != SKY_WP_WAIT_HEADING && wp->state != SKY_WP_NAVIGATING)
    {
        wp->target_fresh = 0u;
    }
    publish(wp);
}
