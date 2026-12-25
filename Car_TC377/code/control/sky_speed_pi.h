#ifndef SKY_SPEED_PI_H
#define SKY_SPEED_PI_H

#include <stdint.h>

typedef struct {
    float kp, ki;
    float out_min, out_max;
    float i_min, i_max;
} sky_speed_pi_cfg_t;

typedef struct {
    sky_speed_pi_cfg_t cfg;
    float integ;             /* 已乘 Ki 的积分贡献，与输出同单位 */
    uint8_t limited;
} sky_speed_pi_t;

void sky_speed_pi_init(sky_speed_pi_t *pi, const sky_speed_pi_cfg_t *cfg);
void sky_speed_pi_reset(sky_speed_pi_t *pi);
float sky_speed_pi_step(sky_speed_pi_t *pi, float reference, float measured, float dt_s);

#endif
