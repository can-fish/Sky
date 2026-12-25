#ifndef SKY_ATTITUDE_H
#define SKY_ATTITUDE_H

#include "code/estimator/sky_imu.h"

/* 车体右手系为前、右、下。四元数从车体系转到以本次航向为基准的水平系。 */
typedef struct { float x, y, z; } sky_vec3_t;
typedef struct { float w, x, y, z; } sky_quat_t;

typedef struct {
    sky_quat_t q;
    uint32_t seq;
    uint32_t t_sample_us;
    uint32_t yaw_ref;       /* 建立新相对航向时递增，不可跨基准计算航向差 */
    int16_t roll_cdeg;      /* 0.01°，右侧下降为正 */
    int16_t pitch_cdeg;     /* 抬头为正 */
    int16_t yaw_cdeg;       /* 右转为正，[-18000, 18000) */
    int16_t lateral_mg;     /* 去重力、短时低通，向右为正 */
    int16_t vertical_mg;    /* 去重力的瞬时竖向分量，向下为正 */
    uint8_t valid;
    uint8_t acc_weight_pct; /* 当前的重力修正权重 */
    uint8_t seen;
    uint8_t stable_count;
    sky_vec3_t stable_mean;
    float weight;
    float lateral_g;
    float yaw_rate_dps;     /* 去偏并映射到车体下轴，右转为正，低通后供转向阻尼使用 */
} sky_attitude_t;

/* 每 1 ms 调用，仅在新鲜六轴样本到达时传播。失联后的重新对准只允许在静止待机进行。 */
void sky_attitude_update(sky_attitude_t *att, const sky_imu_t *imu, uint32_t now_us, uint8_t can_align);

#endif
