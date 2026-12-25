#ifndef SKY_IMU660RA_CONFIG_H
#define SKY_IMU660RA_CONFIG_H

#include "code/bsp/sky_mini_z129_config.h"

/* P4 的片选只有一个。选择 SPI 转角编码器时默认让出整个接口。 */
#ifndef SKY_IMU_ENABLED
#define SKY_IMU_ENABLED (SKY_Z129_MODE != SKY_Z129_SPI)
#endif
#if SKY_IMU_ENABLED && SKY_Z129_MODE == SKY_Z129_SPI
#error "P4 cannot be used by both IMU660RA and SPI steering encoder"
#endif

/* 单面标定时静止应读到 +1 g 的轴，+1/+2/+3 为 X/Y/Z，负值表示反向。 */
#ifndef SKY_IMU_GRAVITY_AXIS
#define SKY_IMU_GRAVITY_AXIS 3
#endif
#if SKY_IMU_GRAVITY_AXIS == 0 || SKY_IMU_GRAVITY_AXIS < -3 || SKY_IMU_GRAVITY_AXIS > 3
#error "Expected a signed gravity axis from 1 to 3"
#endif

#define SKY_IMU_PERIOD_US    5000u  /* 芯片 800 Hz，台架取最新的一组，目标 200 Hz */
#define SKY_IMU_CAL_SAMPLES   200u

#endif
