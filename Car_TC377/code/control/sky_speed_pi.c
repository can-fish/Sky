#include "code/control/sky_speed_pi.h"

static float clampf(float v, float lo, float hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

void sky_speed_pi_init(sky_speed_pi_t *pi, const sky_speed_pi_cfg_t *cfg)
{
    pi->cfg   = *cfg;
    pi->integ = 0.0f;
}

void sky_speed_pi_reset(sky_speed_pi_t *pi)
{
    pi->integ = 0.0f;
}

float sky_speed_pi_step(sky_speed_pi_t *pi, float target, float measured,
                        float dt_s)
{
    float err   = target - measured;
    float integ = clampf(pi->integ + pi->cfg.ki * err * dt_s,
                         pi->cfg.i_min, pi->cfg.i_max);
    float out   = pi->cfg.kp * err + integ;

    if (out > pi->cfg.out_max)
    {
        out = pi->cfg.out_max;
        if (err > 0.0f)
        {
            integ = pi->integ;      /* 已顶上限且仍在加油：本周期不累积 */
        }
    }
    else if (out < pi->cfg.out_min)
    {
        out = pi->cfg.out_min;
        if (err < 0.0f)
        {
            integ = pi->integ;      /* 已顶下限且仍在减油：本周期不累积 */
        }
    }

    pi->integ = integ;
    return out;
}
