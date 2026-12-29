#ifndef SKY_POSE_H
#define SKY_POSE_H

#include "code/estimator/sky_gps.h"
#include "code/estimator/sky_heading.h"
#include "code/estimator/sky_odometry.h"

typedef enum {
    SKY_POSE_UNINITIALIZED, SKY_POSE_WAIT_CALIBRATION, SKY_POSE_RELATIVE,
    SKY_POSE_ALIGNING, SKY_POSE_FUSED, SKY_POSE_PREDICT,
    SKY_POSE_DEGRADED, SKY_POSE_LOST
} sky_pose_state_t;

typedef enum {
    SKY_POSE_REASON_NONE, SKY_POSE_REASON_SCALE, SKY_POSE_REASON_ORIGIN,
    SKY_POSE_REASON_HEADING, SKY_POSE_REASON_ODOMETRY, SKY_POSE_REASON_CONTACT,
    SKY_POSE_REASON_GPS_WAIT, SKY_POSE_REASON_GPS_AGE, SKY_POSE_REASON_GPS_QUALITY,
    SKY_POSE_REASON_GPS_JUMP, SKY_POSE_REASON_GPS_MOTION, SKY_POSE_REASON_COAST
} sky_pose_reason_t;

typedef enum { SKY_POSE_FRAME_NONE, SKY_POSE_FRAME_RELATIVE, SKY_POSE_FRAME_MAP } sky_pose_frame_t;

typedef struct {
    int32_t lat_e7, lon_e7;
    uint32_t generation;
    uint8_t valid;
} sky_pose_origin_t;

typedef struct {
    float x_mm, y_mm, yaw_deg, speed_mm_s, travel_mm, residual_mm;
    float odom_e_mm, odom_n_mm;
    uint32_t t_us, gps_us, gps_age_us, seq;
    uint32_t gps_accepted, gps_rejected, transitions;
    sky_pose_state_t state;
    sky_pose_reason_t reason, gps_reason;
    sky_pose_frame_t frame;
    uint8_t position_valid, heading_valid, odom_map_valid, residual_valid;
} sky_vehicle_pose_t;

typedef struct {
    uint32_t t_us;
    uint8_t from, to, reason;
} sky_pose_event_t;

#define SKY_POSE_EVENTS 8u
typedef struct {
    sky_vehicle_pose_t out;
    sky_pose_event_t event[SKY_POSE_EVENTS];
    sky_pose_origin_t origin;
    float east, north, odom_e, odom_n, coast_mm, candidate_e, candidate_n;
    uint32_t gps_seq, rx_us, utc_ms, last_fix_us, candidate_us, expected_gap_us;
    uint32_t motion_seq, motion_us, yaw_ref, blocked_us;
    uint16_t yaw_cdeg;
    uint8_t tracking, seen_gps, seen_motion, have_yaw, candidate, blocked;
    uint8_t odom_map_valid, event_next;
} sky_pose_estimator_t;

/* Diagnostic-only estimator. Never consumed by the live actuator path.
 * GPS stamp is local receive time; true measurement-lag compensation is
 * intentionally not attempted until acquisition latency has been measured. */
void sky_pose_update(sky_pose_estimator_t *p, const sky_pose_origin_t *origin,
                     const sky_gps_t *gps, const sky_heading_t *h,
                     const sky_attitude_t *att, const sky_odometry_t *odo, uint32_t now);

#endif
