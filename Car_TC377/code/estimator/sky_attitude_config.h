#ifndef SKY_ATTITUDE_CONFIG_H
#define SKY_ATTITUDE_CONFIG_H

#include "code/bsp/sky_imu660ra_config.h"

/* 带符号的 IMU 轴号。车顶方向沿用 S5 静止重力配置，车右由前向叉乘上向确定。 */
#ifndef SKY_ATT_FORWARD_AXIS
#define SKY_ATT_FORWARD_AXIS 1
#endif
#if SKY_ATT_FORWARD_AXIS < -3 || SKY_ATT_FORWARD_AXIS > 3 || SKY_ATT_FORWARD_AXIS == 0 || \
    SKY_ATT_FORWARD_AXIS == SKY_IMU_GRAVITY_AXIS || SKY_ATT_FORWARD_AXIS == -SKY_IMU_GRAVITY_AXIS
#error "Select distinct, nonzero IMU forward and up axes (+/-1, +/-2, +/-3)"
#endif

/* 台架初值，按实测日志调整。阈值从全权重线性衰减至零。 */
#define SKY_ATT_TILT_GAIN       1.4f  /* 重力修正速率，1/s */
#define SKY_ATT_NORM_LOW        0.04f /* 加速度模长偏离 1 g */
#define SKY_ATT_NORM_HIGH       0.12f
#define SKY_ATT_DIFF_LOW        0.025f /* 归一化实测与预测重力的向量差 */
#define SKY_ATT_DIFF_HIGH       0.09f
#define SKY_ATT_TURN_LOW_DPS    5.0f   /* 绕地面竖直轴的转速绝对值 */
#define SKY_ATT_TURN_HIGH_DPS  18.0f
#define SKY_ATT_RELOCK_SAMPLES 40u    /* 失联恢复后，停车静止约 200 ms */
#define SKY_ATT_RATE_TAU_S      0.04f  /* 车体横摆角速度低通时间常数 */

#endif
