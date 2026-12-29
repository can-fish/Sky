#ifndef SKY_ODOMETRY_H
#define SKY_ODOMETRY_H
#include "code/actuator/sky_bldc_feedback.h"
#include "code/estimator/sky_attitude.h"

typedef enum {
    SKY_ODO_CONTACT_UNKNOWN = 0, SKY_ODO_GROUNDED, SKY_ODO_STATIONARY,
    SKY_ODO_SLIP, SKY_ODO_AIRBORNE
} sky_odo_contact_t;

typedef enum {
    SKY_ODO_BASELINE = 0, SKY_ODO_OK, SKY_ODO_UNSCALED, SKY_ODO_FEEDBACK,
    SKY_ODO_HEADING, SKY_ODO_SAMPLE_GAP, SKY_ODO_DIRECTION, SKY_ODO_REFERENCE,
    SKY_ODO_NO_CONTACT, SKY_ODO_UNRELIABLE_WHEEL, SKY_ODO_STOPPED
} sky_odo_status_t;

typedef struct {
    uint32_t segment, seq, time_us, yaw_ref, origin_ref, resume_after_us;
    int32_t rpm;
    int16_t yaw, initial_yaw;
    float mm_per_turn, turns, travel_mm, x_mm, y_mm, delta_mm, speed_mm_s;
    sky_odo_status_t status;
    uint8_t primed, valid, continuity, origin_set, heading_frame, await_new;
} sky_odometry_t;

/* Body start frame (+X forward, +Y right). A lost interval is never integrated.
 * valid describes the most recently accepted increment, not the full route.
 * continuity is latched false after a discontinuity until an explicit reset.
 * Distance/speed require a calibrated scale and confirmed contact. */
void sky_odometry_reset(sky_odometry_t *o, float motor_turns_per_wheel);
void sky_odometry_observe(sky_odometry_t *o, const sky_bldc_feedback_t *fb,
                          const sky_attitude_t *a, uint32_t now, sky_odo_contact_t contact);
/* Explicit ground-only adapter for host tests and trusted bench callers. */
void sky_odometry_step(sky_odometry_t *o, const sky_bldc_feedback_t *fb,
                       const sky_attitude_t *a, uint32_t now);
#endif
