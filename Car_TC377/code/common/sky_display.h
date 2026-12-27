#ifndef SKY_DISPLAY_H
#define SKY_DISPLAY_H
#include "code/common/sky_contracts.h"
#include "code/common/sky_trial.h"

#ifndef SKY_TFT_ENABLED
#define SKY_TFT_ENABLED 1
#endif

/* Motor shaft RPM and total drive time, including the startup ramp. */
#define SKY_TIMED_MIN_RPM     1100u
#define SKY_TIMED_MAX_RPM     1500u
#define SKY_TIMED_STEP_RPM     100u
#define SKY_TIMED_TRIP_RPM    1800u
#define SKY_TIMED_MIN_MS       500u
#define SKY_TIMED_MAX_MS      5000u
#define SKY_TIMED_STEP_MS      500u
typedef struct { uint16_t rpm, ms; } sky_timed_config_t;
#define SKY_TIMED_DEFAULT { .rpm = 1200u, .ms = 1000u }
typedef enum { TIMER_IDLE, TIMER_RUN, TIMER_DONE, TIMER_KEY, TIMER_LINK, TIMER_FAST, TIMER_FAULT } sky_timer_state_t;

typedef enum { UI_MENU, UI_CAMERA, UI_SENSORS, UI_SETUP, UI_DRIVE,
               UI_VISION, UI_AUTO_SETUP, UI_AUTO_TEST } sky_page_t;
typedef struct {
    uint32_t time_us, generation, rpm, target, speed_mm_s;
    sky_timed_config_t timed;
    sky_trial_config_t trial;
    uint8_t block, result, phase, passed, completed, leg, view, quality, vision_ok;
    uint16_t left_s;
    int16_t path_x, path_y;
    uint16_t remaining_ms;
    uint8_t field, timer;
    sky_dl1b_sample_t tof;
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
    uint8_t field, panel_fresh;
    uint8_t enabled, page, selected, candidate, count, armed, start_held, running, manual;
} sky_menu_t;

#endif
