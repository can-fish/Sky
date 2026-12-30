#ifndef SKY_BENCH_H
#define SKY_BENCH_H

#include "code/actuator/sky_bldc.h"
#include "code/actuator/sky_bldc_feedback.h"
#include "code/actuator/sky_servo.h"
#include "code/actuator/sky_steer_angle.h"
#include "code/control/sky_speed.h"
#include "code/control/sky_heading_ctrl.h"
#include "code/estimator/sky_imu.h"
#include "code/estimator/sky_attitude.h"
#include "code/estimator/sky_odometry.h"
#include "code/estimator/sky_motion.h"
#include "code/estimator/sky_pose.h"
#include "code/estimator/sky_gps.h"
#include "code/estimator/sky_heading.h"
#include "code/mission/sky_waypoint.h"
#include "code/mission/sky_ground_run.h"
#include "code/common/sky_display.h"

typedef struct {
    uint8_t armed;
    uint8_t candidate;
    uint8_t samples;
    int16_t request_pm;
} sky_steer_keys_t;

typedef struct {
    sky_ground_observation_t obs;
    sky_ground_run_config_t limits;
    uint32_t start_us, area_us, gap_us, turn_us;
    sky_trial_status_t block, result;
    uint8_t active, have, vision_ok, vision_issue, area, gap, turn;
} sky_trial_t;

/* CPU0 独占。S2 控制台架和选装的无翼实车联调模式。 */
typedef struct {
    sky_app_state_t app;
    sky_gate_t gate;
    sky_bldc_t motor;
    sky_bldc_feedback_t feedback;
    sky_speed_t speed;
    sky_servo_t servo;
    sky_steer_angle_t angle;
    sky_imu_t imu;
    sky_attitude_t attitude;
    sky_odometry_t odometry;
    sky_motion_t motion;
    sky_contact_evidence_t contact_hint; /* no validated live producer yet */
    sky_pose_estimator_t pose;
    sky_pose_origin_t map_origin;
    sky_gps_t gps;
    sky_heading_t heading;
    sky_heading_ctrl_t heading_ctrl;
    sky_waypoint_t waypoint;
    sky_ground_run_config_t ground_config;
    sky_ground_run_t ground_run;
    sky_trial_t trial;
    uint8_t ground_enabled;
    uint16_t saved_target_cdeg;     /* 导航退出时恢复独立航向控制的配置 */
    uint8_t saved_ctrl_mode;
    uint8_t saved_ctrl_enabled;
    uint8_t nav_active;
    uint8_t nav_switch_stop;
    sky_steer_keys_t steer_keys;
    uint32_t report_seq, report_us, calibration_seen, aux_us;
    uint8_t aux_fresh;
    sky_menu_t menu;
    uint32_t timed_start_us;
    sky_timer_state_t timer;
    uint8_t fault_driver_diag, pwm_rearm;
    uint8_t fault_loss;
    uint16_t fault_pm;
    uint32_t fault_rpm;
    uint8_t timed_enabled;
    uint32_t sample_base_us;
    uint32_t control_base_us;
    uint32_t missed_samples;
    uint32_t control_cycles;
    uint8_t keys;  /* 本次采样的 S2..S5，供消抖和诊断共用 */
    uint8_t stable_samples;
    uint8_t key_armed;
    uint8_t press_pending;
    uint8_t cal_armed;
    uint8_t cal_samples;
} sky_bench_t;

void sky_bench_init(sky_bench_t *bench);
void sky_menu_enable(sky_bench_t *bench);
void sky_bench_enable_timer(sky_bench_t *bench);
void sky_bench_enable_ground_run(sky_bench_t *bench, const sky_ground_run_config_t *config);
void sky_bench_poll(sky_bench_t *bench, uint32_t now_us);

#endif
