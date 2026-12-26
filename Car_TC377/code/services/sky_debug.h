#ifndef SKY_DEBUG_H
#define SKY_DEBUG_H

#include "code/actuator/sky_bldc.h"
#include "code/actuator/sky_bldc_feedback.h"
#include "code/actuator/sky_servo.h"
#include "code/actuator/sky_steer_angle.h"
#include "code/control/sky_speed.h"
#include "code/control/sky_heading_ctrl.h"
#include "code/estimator/sky_imu.h"
#include "code/estimator/sky_attitude.h"
#include "code/estimator/sky_gps.h"
#include "code/estimator/sky_heading.h"
#include "code/mission/sky_waypoint.h"

/* CPU2 私有的只发诊断。一次保留一行，拥塞时合并后续状态。 */
typedef struct {
    char line[1280];
    uint16_t length;
    uint16_t sent;
    uint32_t base_us;
    uint32_t dropped;
    sky_app_state_t last_app;
    sky_bldc_state_t last_motor;
    sky_fault_t last_fault;
    sky_motor_direction_t last_dir;
    sky_speed_mode_t last_speed;
    sky_angle_state_t last_angle;
    sky_angle_cal_t last_cal;
    sky_imu_state_t last_imu;
    sky_imu_cal_t last_imu_cal;
    sky_gps_state_t last_gps;
    sky_heading_state_t last_heading;
    sky_hctrl_state_t last_hctrl;
    uint8_t last_gps_speed_valid;
    uint32_t last_yaw_ref;
    uint32_t nav_base_us;           /* 低频导航记录的周期基准 */
    uint32_t last_nav_solve;
    sky_wp_state_t last_nav_state;
    sky_wp_reason_t last_nav_reason;
    uint8_t nav_pending;
    uint32_t peak_seq;
    uint16_t bump_mg;
    uint8_t last_att_valid;
    uint16_t last_target_rpm;
    uint16_t last_steer_us;
    uint8_t ready;
    uint8_t pending;
} sky_debug_t;

void sky_debug_init(sky_debug_t *debug);
void sky_debug_timeout(sky_debug_t *debug, uint32_t now_us);
void sky_debug_poll(sky_debug_t *debug, uint32_t now_us, sky_app_state_t app,
                    const sky_gate_t *gate, const sky_bldc_t *motor,
                    const sky_bldc_feedback_t *fb, const sky_servo_t *servo,
                    const sky_speed_t *speed, const sky_steer_angle_t *angle,
                    const sky_imu_t *imu, const sky_attitude_t *att, const sky_gps_t *gps,
                    const sky_heading_t *heading, const sky_heading_ctrl_t *ctrl,
                    const sky_waypoint_t *wp, uint8_t keys, uint32_t missed);

#endif
