#ifndef SKY_STEER_ANGLE_H
#define SKY_STEER_ANGLE_H

#include "code/bsp/sky_mini_z129.h"

typedef enum {
    SKY_ANGLE_OFF = 0, SKY_ANGLE_WAIT, SKY_ANGLE_CHECK, SKY_ANGLE_IO, SKY_ANGLE_STALE,
    SKY_ANGLE_NO_ZERO, SKY_ANGLE_SCALE, SKY_ANGLE_RANGE, SKY_ANGLE_OK
} sky_angle_state_t;

typedef enum {
    SKY_CAL_IDLE = 0, SKY_CAL_BUSY, SKY_CAL_DONE, SKY_CAL_REJECT
} sky_angle_cal_t;

typedef struct {
    sky_z129_t device;
    sky_angle_state_t state;
    sky_angle_cal_t cal;
    uint32_t seq;
    uint32_t t_sample_us;
    uint16_t raw;
    uint16_t zero;
    int16_t angle_cdeg;  /* 右正左负，单位 0.01°，仅 valid 时有意义 */
    uint8_t calibrated;
    uint8_t valid;
    uint32_t cal_start_us;
    int32_t cal_sum;
    uint16_t cal_anchor;
    uint8_t cal_count;
} sky_steer_angle_t;

void sky_steer_angle_init(sky_steer_angle_t *angle);
void sky_steer_angle_poll(sky_steer_angle_t *angle, uint32_t now_us, uint8_t request, uint8_t allowed);

#endif
