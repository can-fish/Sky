#ifndef SKY_IMU_H
#define SKY_IMU_H

#include "code/bsp/sky_imu660ra.h"

typedef enum {
    SKY_IMU_CAL_WAIT = 0, SKY_IMU_CAL_AUTO, SKY_IMU_CAL_BUSY, SKY_IMU_CAL_DONE, SKY_IMU_CAL_REJECT
} sky_imu_cal_t;

typedef struct {
    sky_imu660ra_t device;
    uint32_t seq;
    uint32_t t_sample_us;
    int32_t acc_mg[3];      /* 传感器坐标系，保留重力 */
    int32_t gyro_mdps[3];   /* 毫度/秒 */
    int32_t acc_bias_mg[3];
    int32_t gyro_bias_mdps[3];
    uint32_t zero_seq;       /* 最近一次成功校零时的样本序号 */
    int32_t rest_mg[3];      /* 该静止窗的去偏加速度均值，供姿态初始对准 */
    uint8_t valid;
    uint8_t gyro_zero;
    uint8_t acc_zero;
    sky_imu_cal_t cal;
    uint32_t request_us;
    uint16_t samples;
    int32_t sum[6];
    int16_t low[6];
    int16_t high[6];
} sky_imu_t;

void sky_imu_init(sky_imu_t *imu, uint32_t now_us);
/* 每 1 ms 消费最新一帧。上电自动校陀螺，待机人工请求额外校准加速度。 */
void sky_imu_update(sky_imu_t *imu, uint8_t request, uint8_t allowed);

#endif
