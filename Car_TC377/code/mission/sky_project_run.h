#ifndef SKY_PROJECT_RUN_H
#define SKY_PROJECT_RUN_H
#include "code/common/sky_survey.h"
#include "code/estimator/sky_pose.h"
#include "code/common/sky_ground_observation.h"

typedef enum { SKY_PROJECT_WAIT, SKY_PROJECT_ALIGN, SKY_PROJECT_ROAD,
    SKY_PROJECT_APPROACH, SKY_PROJECT_CONFIRM, SKY_PROJECT_EXECUTE,
    SKY_PROJECT_VERIFY_EXIT, SKY_PROJECT_DONE, SKY_PROJECT_HOLD } sky_project_phase_t;
typedef enum { SKY_PROJECT_REASON_NONE, SKY_PROJECT_WAIT_POSE, SKY_PROJECT_WAIT_VISION,
    SKY_PROJECT_MAP_MISMATCH, SKY_PROJECT_MAP_CHANGED, SKY_PROJECT_GPS_UNRELIABLE,
    SKY_PROJECT_HEADING_MISMATCH, SKY_PROJECT_MOTION_CONFLICT, SKY_PROJECT_OBSTACLE
} sky_project_reason_t;
typedef enum { SKY_PROJECT_UNSEEN, SKY_PROJECT_ENTRY, SKY_PROJECT_INSIDE,
    SKY_PROJECT_EXIT, SKY_PROJECT_CLEAR } sky_project_evidence_t;

typedef struct {
    uint32_t seq, t_us;
    sky_project_evidence_t evidence;
    uint8_t valid, type;
} sky_project_observation_t;

typedef struct {
    uint16_t id, approach_mm, heading_cdeg;
    int32_t entry_x, entry_y, exit_x, exit_y;
    uint8_t type, has_exit, heading_valid;
} sky_project_target_t;

typedef struct {
    const sky_vehicle_pose_t *pose;
    const sky_project_observation_t *vision;
    const sky_project_target_t *map;
    uint32_t revision;
    uint8_t count, enabled, mapped, single, selected;
    uint8_t motion_conflict, blocked_front;
} sky_project_run_input_t;

/* Diagnostic/planning output only. No throttle/steering commands. A project
 * is recognized and completed by distinct fresh vision observations. */
typedef struct {
    sky_project_phase_t phase, resume;
    sky_project_reason_t reason;
    uint32_t revision, vision_seq, vision_us;
    uint16_t target_id;
    uint8_t index, completed, type, seen, entries, exits, started, inside;
} sky_project_run_t;

sky_project_observation_t sky_project_observation(const sky_project_run_t *r,
    const sky_ground_observation_t *v,uint8_t valid,uint8_t bypass_context);

void sky_project_run_update(sky_project_run_t *r, const sky_project_run_input_t *in, uint32_t now);
#endif
