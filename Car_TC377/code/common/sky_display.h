#ifndef SKY_DISPLAY_H
#define SKY_DISPLAY_H
#include "code/common/sky_contracts.h"
#include "code/common/sky_trial.h"
#include "code/common/sky_vision.h"
#include "code/common/sky_survey.h"

#ifndef SKY_TFT_ENABLED
#define SKY_TFT_ENABLED 1
#endif

/* Motor shaft RPM and total drive time, including the startup ramp. */
#define SKY_TIMED_MIN_RPM     1100u
#define SKY_TIMED_MAX_RPM     2700u
#define SKY_TIMED_STEP_RPM     100u
#define SKY_TIMED_MIN_MS       500u
#define SKY_TIMED_MAX_MS      5000u
#define SKY_TIMED_STEP_MS      500u
#define SKY_TIMED_MIN_PCT 2u
#define SKY_TIMED_START_PCT 12u
#define SKY_TIMED_MAX_PCT 15u
#define SKY_TIMED_MIN_WAIT 300u
#define SKY_TIMED_MAX_WAIT 1000u
#define SKY_TIMED_STEP_WAIT 100u
typedef struct { uint16_t rpm, ms, start_pct, max_pct, timeout_ms; } sky_timed_config_t;
#define SKY_TIMED_DEFAULT { .rpm = 1500u, .ms = 2000u, .start_pct = 6u, .max_pct = 8u, .timeout_ms = 600u }
static inline uint8_t sky_timed_valid(const sky_timed_config_t *c)
{
    return c->rpm >= SKY_TIMED_MIN_RPM && c->rpm <= SKY_TIMED_MAX_RPM &&
           c->rpm % SKY_TIMED_STEP_RPM == 0u &&
           c->ms >= SKY_TIMED_MIN_MS && c->ms <= SKY_TIMED_MAX_MS && c->ms % SKY_TIMED_STEP_MS == 0u &&
           c->start_pct >= SKY_TIMED_MIN_PCT && c->start_pct <= SKY_TIMED_START_PCT &&
           c->start_pct <= c->max_pct && c->max_pct <= SKY_TIMED_MAX_PCT &&
           c->timeout_ms >= SKY_TIMED_MIN_WAIT && c->timeout_ms <= SKY_TIMED_MAX_WAIT &&
           c->timeout_ms % SKY_TIMED_STEP_WAIT == 0u;
}
/* Version 1: RPM/100, duration/500, starting %, maximum %, timeout/100. */
static inline uint32_t sky_timed_pack(sky_timed_config_t c)
{
    return c.rpm / 100u | (c.ms / 500u << 5) | ((uint32_t)c.start_pct << 9) |
           ((uint32_t)c.max_pct << 13) | (c.timeout_ms / 100u << 17);
}
static inline uint8_t sky_timed_unpack(uint32_t word, sky_timed_config_t *out)
{
    sky_timed_config_t c = { (uint16_t)((word & 31u) * 100u), (uint16_t)(((word >> 5) & 15u) * 500u),
        (uint16_t)((word >> 9) & 15u), (uint16_t)((word >> 13) & 15u),
        (uint16_t)(((word >> 17) & 15u) * 100u) };
    if ((word >> 21) || !sky_timed_valid(&c)) { return 0; }
    *out = c;
    return 1;
}
enum { TIMED_DEFAULTS, TIMED_SAVED, TIMED_DIRTY, TIMED_SAVE_FAILED };
static inline uint16_t sky_timed_trip(uint16_t rpm)
{
    if (rpm > SKY_TIMED_MAX_RPM) { return 1800u; }
    return rpm <= 1500u ? 1800u : (uint16_t)(rpm + 300u);
}
static inline uint8_t sky_timed_equal(sky_timed_config_t a, sky_timed_config_t b)
{
    return a.rpm == b.rpm && a.ms == b.ms && a.start_pct == b.start_pct &&
           a.max_pct == b.max_pct && a.timeout_ms == b.timeout_ms;
}
typedef enum { TIMER_IDLE, TIMER_RUN, TIMER_DONE, TIMER_KEY, TIMER_LINK, TIMER_FAST, TIMER_FAULT } sky_timer_state_t;

typedef enum { UI_MENU, UI_CAMERA, UI_SENSORS, UI_SETUP, UI_DRIVE,
               UI_VISION, UI_AUTO_SETUP, UI_AUTO_TEST, UI_MAP } sky_page_t;
typedef struct {
    uint32_t time_us, generation, rpm, target, speed_mm_s;
    sky_timed_config_t timed;
    sky_trial_config_t trial;
    uint8_t block, result, phase, passed, completed, leg, view, quality, vision_ok;
    uint16_t left_s;
    int16_t path_x, path_y;
    uint16_t remaining_ms;
    uint8_t fault_loss;
    uint16_t fault_pm;
    uint32_t fault_rpm;
    uint8_t field, timer, driver_diag, fault_driver_diag, timed_save, pwm_rearm;
    sky_tuning_t tune;
    sky_dl1b_sample_t tof;
    sky_map_t map;
    int32_t odo_x, odo_y, fused_x, fused_y;
    uint8_t fused_valid, pose_state, map_edit, map_cursor;
    uint8_t odo_valid, scaled;
    int16_t roll, pitch, yaw;
    uint16_t pulse;
    uint8_t page, selected, app, fault, ground;
    uint8_t imu, cal, attitude, gps, sats, speed_valid, fb, servo;
} sky_panel_data_t;
typedef struct {
    uint32_t generation, time_us;
    sky_timed_config_t timed;
    sky_trial_config_t trial;
    uint8_t page, trial_ready;
} sky_panel_stamp_t;

typedef struct {
    uint32_t generation, last_update;
    sky_timed_config_t timed;
    sky_trial_config_t trial;
    uint8_t field, panel_fresh, timed_save;
    uint8_t enabled, page, selected, candidate, count, armed, start_held, running, manual;
    uint8_t map_edit, map_cursor;
    uint32_t map_origin_epoch;
} sky_menu_t;

#endif
