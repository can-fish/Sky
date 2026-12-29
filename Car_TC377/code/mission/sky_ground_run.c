#include "code/mission/sky_ground_run.h"
#include "code/common/sky_contracts.h"
#include "code/common/sky_stamp.h"
#include "code/control/sky_speed_config.h"
#include <math.h>

#define MIN_QUALITY 70u
#define CONFIRM_FRAMES 3u
#define STEER_SLEW_PM 60

uint8_t sky_ground_fresh(const sky_ground_observation_t *o, uint32_t now)
{
    return o && o->valid == 1u && o->quality >= MIN_QUALITY && o->quality <= 100u &&
           o->view <= SKY_VIEW_FINISH && sky_fresh_ms(now, o->t_capture_us, SKY_AGE_VISION_MS);
}

static uint8_t target_valid(int32_t x, int32_t y)
{
    return x >= 100 && x <= 4000 && y >= -2500 && y <= 2500;
}

uint8_t sky_ground_path_valid(const sky_ground_observation_t *obs)
{
    return obs && target_valid(obs->path_x_mm, obs->path_y_mm);
}

uint8_t sky_ground_geometry_valid(const sky_ground_run_config_t *cfg)
{
    return cfg->wheelbase_mm >= 200u && cfg->wheelbase_mm <= 600u &&
           cfg->full_steer_mrad >= 150u && cfg->full_steer_mrad <= 900u;
}

uint8_t sky_ground_config_valid(const sky_ground_run_config_t *cfg)
{
    return cfg->crawl_rpm && cfg->crawl_rpm < cfg->cruise_rpm &&
           cfg->cruise_rpm <= SKY_SPEED_MAX_RPM && sky_ground_geometry_valid(cfg) &&
           cfg->gap_clear_mm && cfg->brake_mm;
}

uint8_t sky_ground_run_ready(const sky_ground_run_config_t *cfg,
                             const sky_ground_observation_t *obs, uint32_t now,
                             uint8_t imu_valid)
{
    return sky_ground_config_valid(cfg) && imu_valid && sky_ground_fresh(obs, now) &&
           obs->view == SKY_VIEW_PATH && sky_ground_path_valid(obs);
}

void sky_ground_run_stop(sky_ground_run_t *r, sky_ground_result_t reason)
{
    if (r->phase != SKY_GROUND_FINISHED && r->phase != SKY_GROUND_STOPPED)
    {
        r->phase = SKY_GROUND_STOPPED;
        r->result = reason;
    }
    r->rpm = 0u;
    r->steer_pm = 0;
}

static void change(sky_ground_run_t *r, sky_ground_phase_t phase)
{
    r->phase = phase;
    r->streak = 0u;
}

int16_t sky_ground_steering(const sky_ground_run_config_t *cfg, int32_t x, int32_t y, int16_t old)
{
    float curvature = (2.0f * y) / (x * x + y * y);
    int32_t request = (int32_t)(atanf(cfg->wheelbase_mm * curvature) *
                                (1000000.0f / cfg->full_steer_mrad));
    if (request > 1000) { request = 1000; }
    if (request < -1000) { request = -1000; }
    if (request > old + STEER_SLEW_PM) { request = old + STEER_SLEW_PM; }
    if (request < old - STEER_SLEW_PM) { request = old - STEER_SLEW_PM; }
    return (int16_t)request;
}

static uint8_t accept_frame(sky_ground_run_t *r, const sky_ground_observation_t *o)
{
    if (r->seen && (o->seq - r->last_seq == 0u || o->seq - r->last_seq >= 0x80000000u ||
                    o->t_capture_us - r->last_capture_us == 0u ||
                    o->t_capture_us - r->last_capture_us >= 0x80000000u))
    {
        return 0u;
    }
    r->seen = 1u;
    r->last_seq = o->seq;
    r->last_capture_us = o->t_capture_us;
    if (o->view != r->candidate)
    {
        r->candidate = o->view;
        r->streak = 0u;
    }
    if (r->streak < CONFIRM_FRAMES) { ++r->streak; }
    return 1u;
}

static uint8_t confirm(const sky_ground_run_t *r, sky_ground_view_t view)
{
    return r->candidate == view && r->streak >= CONFIRM_FRAMES;
}

static uint8_t cones(sky_ground_run_t *r, const sky_ground_run_config_t *cfg,
                     const sky_ground_observation_t *o, uint8_t new_frame,
                     int32_t *x, int32_t *y)
{
    if (o->gap_count != r->gaps) { return 0u; }
    /* 同一穿越记录可重复上报，但不得改写已经确认的方向。 */
    if (r->passed && o->gap_passed == r->passed && o->gap_side != r->last_side) { return 0u; }
    if (new_frame && o->gap_passed != r->passed)
    {
        if (!r->gap_armed || o->gap_passed != r->passed + 1u || o->gap_passed > r->gaps ||
            (o->gap_side != -1 && o->gap_side != 1) || o->gap_side == r->last_side)
        {
            return 0u;
        }
        r->passed = o->gap_passed;
        r->last_side = o->gap_side;
        r->gap_armed = 0u;
    }
    if (r->passed == r->gaps) { return 1u; }
    if (o->gap_target != r->passed + 1u || o->gap_width_mm < cfg->gap_clear_mm ||
        !target_valid(o->gap_x_mm, o->gap_y_mm))
    {
        /* 最后靠近间隙时，间隙中点可落到前视距离以内。保持沿可行通路跟踪，
         * 但仅在之前已见到该间隙、且该间隙仍有合格净宽时允许。 */
        return r->gap_armed && o->gap_target == r->passed + 1u &&
               o->gap_width_mm >= cfg->gap_clear_mm && o->gap_x_mm > -100 &&
               o->gap_x_mm < 100 && o->gap_y_mm >= -250 && o->gap_y_mm <= 250;
    }
    r->gap_armed = 1u;
    *x = o->gap_x_mm;
    *y = o->gap_y_mm;
    return 1u;
}

static void complete_element(sky_ground_run_t *r, uint8_t was_cones)
{
    if (was_cones) { r->traversed_cones = 1u; }
    ++r->completed;
    if (r->completed == 2u)
    {
        change(r, r->leg ? SKY_GROUND_TO_FINISH : SKY_GROUND_TO_BYPASS);
    }
    else
    {
        change(r, SKY_GROUND_CRUISE);
    }
}

void sky_ground_run_step(sky_ground_run_t *r, const sky_ground_run_config_t *cfg,
                         const sky_ground_observation_t *o, uint32_t now, uint8_t imu_valid,
                         uint32_t yaw_ref, int16_t yaw_cdeg)
{
    if (r->phase == SKY_GROUND_STOPPED || r->phase == SKY_GROUND_FINISHED) { return; }
    if (!sky_ground_fresh(o, now)) { sky_ground_run_stop(r, SKY_GROUND_OBSERVATION_LOST); return; }
    if (!imu_valid) { sky_ground_run_stop(r, SKY_GROUND_IMU_LOST); return; }
    if (r->phase == SKY_GROUND_WAIT)
    {
        if (!sky_ground_run_ready(cfg, o, now, imu_valid)) { return; }
        change(r, SKY_GROUND_CRUISE);
    }

    uint8_t new_frame = accept_frame(r, o);
    if ((!new_frame && (o->t_capture_us != r->last_capture_us || o->seq != r->last_seq ||
                        o->view != r->candidate)) ||
        !sky_fresh_ms(now, r->last_capture_us, SKY_AGE_VISION_MS))
    {
        sky_ground_run_stop(r, SKY_GROUND_OBSERVATION_LOST);
        return;
    }

    /* 先验证通路，避免无效帧提交穿隙、出区或终点进度。 */
    if (!sky_ground_path_valid(o)) { sky_ground_run_stop(r, SKY_GROUND_PATH_LOST); return; }
    int32_t x = o->path_x_mm, y = o->path_y_mm;
    switch (r->phase)
    {
    case SKY_GROUND_CRUISE:
        if (o->view == SKY_VIEW_APPROACH)
        {
            change(r, SKY_GROUND_APPROACH);
            if (o->entry_mm <= cfg->brake_mm) { sky_ground_run_stop(r, SKY_GROUND_LATE); return; }
        }
        else if (o->view != SKY_VIEW_PATH && o->view != SKY_VIEW_EXIT &&
                 !(r->leg && !r->completed && o->view == SKY_VIEW_BYPASS_EXIT)) { goto wrong_order; }
        break;
    case SKY_GROUND_APPROACH:
        if (confirm(r, SKY_VIEW_TERRAIN)) { change(r, SKY_GROUND_TERRAIN); }
        else if (confirm(r, SKY_VIEW_CONES))
        {
            if (r->traversed_cones || o->gap_count < 2u || o->gap_count > 5u ||
                o->gap_passed || o->gap_target != 1u) { goto gap_fault; }
            r->gaps = o->gap_count;
            r->passed = r->gap_armed = 0u;
            r->last_side = 0;
            change(r, SKY_GROUND_CONES);
            if (!cones(r, cfg, o, new_frame, &x, &y)) { goto gap_fault; }
        }
        else if (o->view == SKY_VIEW_APPROACH && o->entry_mm <= cfg->brake_mm)
        {
            sky_ground_run_stop(r, SKY_GROUND_LATE);
            return;
        }
        else if (o->view != SKY_VIEW_APPROACH && o->view != SKY_VIEW_TERRAIN &&
                 o->view != SKY_VIEW_CONES) { goto wrong_order; }
        break;
    case SKY_GROUND_TERRAIN:
        if (confirm(r, SKY_VIEW_EXIT)) { complete_element(r, 0u); }
        else if (o->view != SKY_VIEW_TERRAIN && o->view != SKY_VIEW_EXIT) { goto wrong_order; }
        break;
    case SKY_GROUND_CONES:
        if (o->view == SKY_VIEW_CONES)
        {
            if (!cones(r, cfg, o, new_frame, &x, &y)) { goto gap_fault; }
        }
        else if (o->view == SKY_VIEW_EXIT)
        {
            if (r->passed != r->gaps) { goto gap_fault; }
            if (confirm(r, SKY_VIEW_EXIT)) { complete_element(r, 1u); }
        }
        else { goto wrong_order; }
        break;
    case SKY_GROUND_TO_BYPASS:
        if (confirm(r, SKY_VIEW_BYPASS)) { change(r, SKY_GROUND_BYPASS); }
        else if (o->view != SKY_VIEW_PATH && o->view != SKY_VIEW_EXIT &&
                 o->view != SKY_VIEW_BYPASS && o->view != SKY_VIEW_RETURN_PATH) { goto wrong_order; }
        break;
    case SKY_GROUND_BYPASS:
        if (confirm(r, SKY_VIEW_BYPASS_EXIT))
        {
            change(r, r->leg ? SKY_GROUND_CRUISE : SKY_GROUND_TO_BARREL);
        }
        else if (o->view != SKY_VIEW_BYPASS && o->view != SKY_VIEW_BYPASS_EXIT) { goto wrong_order; }
        break;
    case SKY_GROUND_TO_BARREL:
        if (confirm(r, SKY_VIEW_BARREL))
        {
            r->yaw_ref = yaw_ref;
            r->turn_yaw_cdeg = yaw_cdeg;
            change(r, SKY_GROUND_TURN);
        }
        else if (o->view != SKY_VIEW_PATH && o->view != SKY_VIEW_BYPASS_EXIT &&
                 o->view != SKY_VIEW_BARREL) { goto wrong_order; }
        break;
    case SKY_GROUND_TURN:
    {
        if (yaw_ref != r->yaw_ref) { sky_ground_run_stop(r, SKY_GROUND_IMU_LOST); return; }
        if (o->view != SKY_VIEW_BARREL && o->view != SKY_VIEW_RETURN_PATH) { goto wrong_order; }
        int32_t turn = (int32_t)yaw_cdeg - r->turn_yaw_cdeg;
        if (turn < 0) { turn = -turn; }
        if (turn > 18000) { turn = 36000 - turn; }
        if (confirm(r, SKY_VIEW_RETURN_PATH) && turn >= 15000)
        {
            r->leg = 1u;
            r->completed = 0u;
            change(r, SKY_GROUND_TO_BYPASS);
        }
        break;
    }
    case SKY_GROUND_TO_FINISH:
        if (confirm(r, SKY_VIEW_FINISH))
        {
            if (!r->traversed_cones) { goto wrong_order; }
            change(r, SKY_GROUND_FINISHED);
            r->rpm = 0u;
            r->steer_pm = 0;
            return;
        }
        if (o->view != SKY_VIEW_PATH && o->view != SKY_VIEW_EXIT &&
            o->view != SKY_VIEW_FINISH) { goto wrong_order; }
        break;
    default:
        goto wrong_order;
    }

    if (r->leg && r->phase == SKY_GROUND_CRUISE && o->view == SKY_VIEW_BYPASS_EXIT)
    {
        /* 返程绕行出口确认当拍仍保持低速，下一拍等待巡航通路。 */
        r->rpm = cfg->crawl_rpm;
    }
    else
    {
        uint8_t cruise = r->phase == SKY_GROUND_CRUISE ||
                         (r->phase == SKY_GROUND_TO_BYPASS && !r->leg && o->view != SKY_VIEW_BYPASS) ||
                         (r->phase == SKY_GROUND_TO_FINISH && o->view != SKY_VIEW_FINISH);
        r->rpm = cruise ? cfg->cruise_rpm : cfg->crawl_rpm;
    }

    if (!target_valid(x, y))
    {
        sky_ground_run_stop(r, SKY_GROUND_PATH_LOST);
        return;
    }
    r->steer_pm = sky_ground_steering(cfg, x, y, r->steer_pm);
    return;

wrong_order:
    sky_ground_run_stop(r, SKY_GROUND_ORDER);
    return;
gap_fault:
    sky_ground_run_stop(r, SKY_GROUND_GAP);
}
