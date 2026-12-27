#ifndef SKY_GROUND_RUN_H
#define SKY_GROUND_RUN_H

#include "code/common/sky_ground_observation.h"

typedef enum {
    SKY_GROUND_WAIT, SKY_GROUND_CRUISE, SKY_GROUND_APPROACH,
    SKY_GROUND_TERRAIN, SKY_GROUND_CONES, SKY_GROUND_TO_BYPASS,
    SKY_GROUND_BYPASS, SKY_GROUND_TO_BARREL, SKY_GROUND_TURN,
    SKY_GROUND_TO_FINISH, SKY_GROUND_FINISHED, SKY_GROUND_STOPPED
} sky_ground_phase_t;

typedef enum {
    SKY_GROUND_OK, SKY_GROUND_OBSERVATION_LOST, SKY_GROUND_IMU_LOST,
    SKY_GROUND_PATH_LOST, SKY_GROUND_LATE, SKY_GROUND_ORDER,
    SKY_GROUND_GAP, SKY_GROUND_CANCELLED
} sky_ground_result_t;

typedef struct {
    uint16_t cruise_rpm, crawl_rpm;
    uint16_t wheelbase_mm, full_steer_mrad;
    uint16_t gap_clear_mm, brake_mm;
} sky_ground_run_config_t;

typedef struct {
    sky_ground_phase_t phase;
    sky_ground_result_t result;
    uint32_t last_seq, last_capture_us;
    uint32_t yaw_ref;
    int16_t turn_yaw_cdeg;
    uint16_t rpm;
    int16_t steer_pm;
    uint8_t leg, completed, gaps, passed;
    int8_t last_side;
    uint8_t seen, candidate, streak, gap_armed, traversed_cones;
} sky_ground_run_t;

uint8_t sky_ground_fresh(const sky_ground_observation_t *obs, uint32_t now);
uint8_t sky_ground_path_valid(const sky_ground_observation_t *obs);
uint8_t sky_ground_geometry_valid(const sky_ground_run_config_t *cfg);
uint8_t sky_ground_config_valid(const sky_ground_run_config_t *cfg);
int16_t sky_ground_steering(const sky_ground_run_config_t *cfg, int32_t x, int32_t y, int16_t old);
/* 初始化或人工重新授权时清零。停止后不能在原进度上重新发车。 */
uint8_t sky_ground_run_ready(const sky_ground_run_config_t *cfg,
                             const sky_ground_observation_t *obs, uint32_t now_us,
                             uint8_t imu_valid);
void sky_ground_run_step(sky_ground_run_t *run, const sky_ground_run_config_t *cfg,
                         const sky_ground_observation_t *obs, uint32_t now_us,
                         uint8_t imu_valid, uint32_t yaw_ref, int16_t yaw_cdeg);
void sky_ground_run_stop(sky_ground_run_t *run, sky_ground_result_t reason);

#endif
