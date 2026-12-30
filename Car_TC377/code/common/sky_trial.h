#ifndef SKY_TRIAL_H
#define SKY_TRIAL_H

#include <stdint.h>

/* Debug limits, motor shaft rpm. Reserve margin between PI target and trip. */
#define SKY_TRIAL_MIN_RPM 1200u
#define SKY_TRIAL_MAX_RPM 1800u
#define SKY_TRIAL_STEP_RPM 100u
#define SKY_TRIAL_MARGIN_RPM 100u
#define SKY_TRIAL_MAX_S 120u
#define SKY_TRIAL_DEFAULT { .mode = TRIAL_OBSERVE, .max_rpm = 1500u, .seconds = 5u }

typedef enum {
    TRIAL_OBSERVE, TRIAL_STEER, TRIAL_TRACK, TRIAL_ELEMENT,
    TRIAL_CONES, TRIAL_BYPASS, TRIAL_TURN, TRIAL_FULL, TRIAL_COUNT
} sky_trial_mode_t;
typedef struct {
    uint16_t max_rpm, seconds;
    uint8_t mode;
} sky_trial_config_t;

typedef enum {
    TRIAL_READY, TRIAL_PASSIVE, TRIAL_SETTINGS, TRIAL_CAL, TRIAL_IMU, TRIAL_VISION,
    TRIAL_PATH, TRIAL_MOVING, TRIAL_KEY, TRIAL_LINK, TRIAL_TIME, TRIAL_FAST,
    TRIAL_AREA_TIMEOUT, TRIAL_GAP_TIMEOUT, TRIAL_TURN_TIMEOUT, TRIAL_ORDER,
    TRIAL_GAP, TRIAL_LATE, TRIAL_COMPLETE, TRIAL_FAULT
} sky_trial_status_t;

/* Display detail when vision_ok is false. Never authorizes a trial. */
enum { TRIAL_OBS_NONE, TRIAL_OBS_INVALID, TRIAL_OBS_EXPIRED };

static inline uint8_t sky_trial_equal(sky_trial_config_t a, sky_trial_config_t b)
{
    return a.mode == b.mode && a.max_rpm == b.max_rpm && a.seconds == b.seconds;
}

#endif
