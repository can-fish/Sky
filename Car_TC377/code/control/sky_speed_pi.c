#include "code/control/sky_speed_pi.h"

static float clamp(float x, float low, float high)
{
    return x < low ? low : (x > high ? high : x);
}

void sky_speed_pi_reset(sky_speed_pi_t *pi)
{
    pi->integ = 0.0f;
    pi->limited = 0u;
}

void sky_speed_pi_init(sky_speed_pi_t *pi, const sky_speed_pi_cfg_t *cfg)
{
    pi->cfg = *cfg;
    sky_speed_pi_reset(pi);
}

float sky_speed_pi_step(sky_speed_pi_t *pi, float reference, float measured, float dt_s)
{
    const sky_speed_pi_cfg_t *cfg = &pi->cfg;
    float error = reference - measured;
    float p = cfg->kp * error;
    float next = clamp(pi->integ + cfg->ki * error * dt_s, cfg->i_min, cfg->i_max);
    float output = p + next;

    /* 条件积分。受输出或上升速率限制时，允许反向误差释放积分。 */
    if (!((output > cfg->out_max && error > 0.0f) ||
          (output < cfg->out_min && error < 0.0f)))
    {
        pi->integ = next;
    }
    pi->limited = output > cfg->out_max || output < cfg->out_min;
    return clamp(output, cfg->out_min, cfg->out_max);
}
