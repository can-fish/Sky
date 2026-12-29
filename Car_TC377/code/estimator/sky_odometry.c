#include "code/estimator/sky_odometry.h"
#include "code/common/sky_chassis.h"
#include "code/common/sky_stamp.h"
#include "code/control/sky_speed_config.h"
#include <math.h>

void sky_odometry_reset(sky_odometry_t *o, float ratio)
{
    *o = (sky_odometry_t){ .continuity = 1u };
    if (ratio > 0.0f && isfinite(ratio)) {
        float scale = SKY_ROLL_MM / ratio;
        if (isfinite(scale) && scale > 0.0f) { o->mm_per_turn = scale; }
    }
}

static void stop(sky_odometry_t *o, sky_odo_status_t status, uint8_t uncertain, uint32_t now)
{
    if (uncertain && o->origin_set) { o->continuity = 0u; }
    o->primed = o->valid = 0u;
    o->delta_mm = o->speed_mm_s = 0.f;
    o->status = status;
    o->await_new = 1u;
    o->resume_after_us = now;
}

static void baseline(sky_odometry_t *o, const sky_bldc_feedback_t *fb,
                     const sky_attitude_t *a, int32_t rpm, sky_odo_status_t status)
{
    ++o->segment;
    if (!o->origin_set) {
        o->origin_set = o->heading_frame = 1u;
        o->origin_ref = a->yaw_ref;
        o->initial_yaw = a->yaw_cdeg;
    }
    o->primed = 1u;
    o->valid = 0u;
    o->delta_mm = o->speed_mm_s = 0.f;
    o->seq = fb->seq;
    o->time_us = fb->t_sample_us;
    o->rpm = rpm;
    o->yaw = a->yaw_cdeg;
    o->yaw_ref = a->yaw_ref;
    o->status = status;
}

void sky_odometry_observe(sky_odometry_t *o, const sky_bldc_feedback_t *fb,
                          const sky_attitude_t *a, uint32_t now, sky_odo_contact_t contact)
{
    if (o->origin_set && a->valid && o->origin_ref != a->yaw_ref) {
        o->heading_frame = o->continuity = 0u;
    }
    if (contact == SKY_ODO_STATIONARY) {
        /* Only a positively identified stop; missing SPDOUT is not proof. */
        stop(o, SKY_ODO_STOPPED, 0u, now);
        return;
    }
    if (contact == SKY_ODO_AIRBORNE || contact == SKY_ODO_SLIP) {
        stop(o, contact == SKY_ODO_SLIP ? SKY_ODO_UNRELIABLE_WHEEL : SKY_ODO_NO_CONTACT, 1u, now);
        return;
    }
    if (!fb->valid || fb->state != SKY_FB_OK || fb->rpm > 110000u ||
        (fb->direction != SKY_DIR_FORWARD && fb->direction != SKY_DIR_REVERSE) ||
        !sky_fresh_ms(now, fb->t_sample_us, SKY_AGE_CONTROL_MS)) {
        stop(o, SKY_ODO_FEEDBACK, 1u, now);
        return;
    }
    if (!a->valid || !sky_fresh_ms(now, a->t_sample_us, SKY_AGE_CONTROL_MS) ||
        a->yaw_cdeg < -18000 || a->yaw_cdeg >= 18000) {
        stop(o, SKY_ODO_HEADING, 1u, now);
        return;
    }
    if (o->await_new) {
        uint32_t since=sky_age_us(fb->t_sample_us,o->resume_after_us);
        if (!since || since>=0x80000000u) { return; }
        o->await_new=0u;
    }
    sky_motor_direction_t forward = SKY_SPEED_EXPECT_REVERSE ? SKY_DIR_REVERSE : SKY_DIR_FORWARD;
    int32_t rpm = fb->direction == forward ? (int32_t)fb->rpm : -(int32_t)fb->rpm;
    if (o->primed && a->yaw_ref == o->yaw_ref &&
        fb->seq == o->seq && fb->t_sample_us == o->time_us && rpm == o->rpm) {
        if (contact != SKY_ODO_GROUNDED) {
            o->valid = o->continuity = 0u;
            o->delta_mm = o->speed_mm_s = 0.f;
            o->status = SKY_ODO_NO_CONTACT;
        }
        return;
    }
    uint32_t dt = sky_age_us(fb->t_sample_us, o->time_us);
    sky_odo_status_t discontinuity = SKY_ODO_BASELINE;
    if (o->primed) {
        if (a->yaw_ref != o->yaw_ref) {
            discontinuity = SKY_ODO_REFERENCE;
        } else if (fb->seq == o->seq || fb->seq - o->seq >= 0x80000000u ||
                   dt >= 0x80000000u) {
            /* Do not let a replayed/edited epoch poison the baseline. */
            stop(o, SKY_ODO_SAMPLE_GAP, 1u, now);
            return;
        } else if (fb->seq != o->seq + 1u || !dt || dt > SKY_AGE_CONTROL_MS * 1000u) {
            discontinuity = SKY_ODO_SAMPLE_GAP;
        } else if (rpm && o->rpm && (rpm < 0) != (o->rpm < 0)) {
            discontinuity = SKY_ODO_DIRECTION;
        } else if (o->status == SKY_ODO_NO_CONTACT && contact == SKY_ODO_GROUNDED) {
            discontinuity = SKY_ODO_NO_CONTACT;
        } else {
            discontinuity = SKY_ODO_OK;
        }
    }
    if (discontinuity != SKY_ODO_OK) {
        if (o->primed) { o->continuity = 0u; }
        baseline(o, fb, a, rpm, discontinuity);
        if (contact != SKY_ODO_GROUNDED) {
            o->status = SKY_ODO_NO_CONTACT;
            o->continuity = 0u;
        }
        return;
    }

    /* Motor shaft turns are still diagnostic when ground contact/scale is unknown. */
    float turns = (o->rpm + rpm) * ((float)dt / 120000000.f);
    o->turns += turns;
    o->valid = 0u;
    o->delta_mm = o->speed_mm_s = 0.f;
    if (contact != SKY_ODO_GROUNDED) {
        o->continuity = 0u;
        o->status = SKY_ODO_NO_CONTACT;
    } else if (!(o->mm_per_turn > 0.f)) {
        o->status = SKY_ODO_UNSCALED;
    } else {
        float ds = turns * o->mm_per_turn;
        float speed = rpm * (o->mm_per_turn / 60.f);
        if (!isfinite(ds) || !isfinite(speed) || fabsf(speed)>30000.f ||
            !isfinite(o->travel_mm + fabsf(ds))) {
            stop(o, SKY_ODO_UNRELIABLE_WHEEL, 1u, now);
            return;
        }
        if (o->heading_frame) {
            int32_t dyaw = (int32_t)a->yaw_cdeg - o->yaw;
            if (dyaw > 18000) { dyaw -= 36000; }
            if (dyaw < -18000) { dyaw += 36000; }
            float h = (o->yaw - o->initial_yaw + 0.5f * dyaw) * (3.14159265f / 18000.0f);
            o->x_mm += ds * cosf(h);
            o->y_mm += ds * sinf(h);
        }
        o->travel_mm += fabsf(ds);
        o->delta_mm = ds;
        o->speed_mm_s = speed;
        o->valid = 1u;
        o->status = SKY_ODO_OK;
    }
    o->seq = fb->seq;
    o->time_us = fb->t_sample_us;
    o->rpm = rpm;
    o->yaw = a->yaw_cdeg;
    o->yaw_ref = a->yaw_ref;
}

void sky_odometry_step(sky_odometry_t *o, const sky_bldc_feedback_t *fb,
                       const sky_attitude_t *a, uint32_t now)
{
    sky_odometry_observe(o, fb, a, now, SKY_ODO_GROUNDED);
}
