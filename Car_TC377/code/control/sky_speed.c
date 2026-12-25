#include "code/control/sky_speed.h"

uint16_t sky_speed_set_target_rpm(sky_speed_t *speed, int32_t rpm)
{
    if (rpm <= 0)
    {
        speed->target_rpm = 0u;
    }
    else
    {
        speed->target_rpm = (uint16_t)((uint32_t)rpm > SKY_SPEED_MAX_RPM ? SKY_SPEED_MAX_RPM : (uint32_t)rpm);
    }
    return speed->target_rpm;
}

void sky_speed_reset(sky_speed_t *speed)
{
    speed->mode = SKY_SPEED_OFF;
    speed->started_us = 0u;
    speed->ref_rpm = 0u;
    speed->request_pm = 0u;
    speed->limited = 0u;
    sky_speed_pi_reset(&speed->pi);
}

void sky_speed_init(sky_speed_t *speed)
{
    /* RUN 的下限保留 1‰ 载波，避免零输出在调速时反复触发停车过渡。 */
    const sky_speed_pi_cfg_t cfg = {
        .kp = SKY_SPEED_KP, .ki = SKY_SPEED_KI,
        .out_min = 1.0f, .out_max = SKY_SPEED_MAX_PM,
        .i_min = 0.0f, .i_max = SKY_SPEED_MAX_PM
    };
    sky_speed_pi_init(&speed->pi, &cfg);
    sky_speed_reset(speed);
    sky_speed_set_target_rpm(speed, SKY_SPEED_TARGET_RPM);
}

static uint16_t ramp(uint32_t ref, uint32_t target)
{
    if (target > ref + SKY_SPEED_RAMP_RPM)
    {
        return (uint16_t)(ref + SKY_SPEED_RAMP_RPM);
    }
    if (ref > target + SKY_SPEED_RAMP_RPM)
    {
        return (uint16_t)(ref - SKY_SPEED_RAMP_RPM);
    }
    return (uint16_t)target;
}

void sky_speed_step(sky_speed_t *speed, uint32_t now_us, uint8_t valid,
                    uint32_t measured_rpm, uint16_t applied_pm)
{
    if (!speed->target_rpm)
    {
        sky_speed_reset(speed);
        return;
    }
    if (speed->mode == SKY_SPEED_OFF)
    {
        speed->started_us = now_us;
        speed->mode = SKY_SPEED_START;
    }
    speed->ref_rpm = ramp(speed->ref_rpm, speed->target_rpm);
    uint32_t ceiling = (uint32_t)applied_pm + SKY_SPEED_RISE_PM;
    if (!valid)
    {
        /* 仅起步时短暂开环。闭环失效由仲裁锁存，不回退到开环。 */
        if (speed->mode != SKY_SPEED_START)
        {
            speed->request_pm = 0u;
            return;
        }
        uint32_t start = ((uint32_t)speed->ref_rpm * SKY_SPEED_RISE_PM + SKY_SPEED_RAMP_RPM - 1u)
                       / SKY_SPEED_RAMP_RPM;
        if (ceiling > SKY_SPEED_START_MAX_PM)
        {
            ceiling = SKY_SPEED_START_MAX_PM;
        }
        speed->limited = start > ceiling;
        speed->request_pm = (uint16_t)(start > ceiling ? ceiling : start);
        return;
    }

    sky_speed_pi_t *pi = &speed->pi;
    pi->cfg.out_max = (float)(ceiling > SKY_SPEED_MAX_PM ? SKY_SPEED_MAX_PM : ceiling);
    if (speed->mode == SKY_SPEED_START)
    {
        /* 从实际输出接管。若实测已偏高，立即允许降油门，不用积分抵消负误差。 */
        float p = pi->cfg.kp * ((float)speed->ref_rpm - (float)measured_rpm);
        float seed = (float)applied_pm - (p > 0.0f ? p : 0.0f);
        pi->integ = seed > 0.0f ? seed : 0.0f;
        speed->mode = SKY_SPEED_PI;
    }
    float output = sky_speed_pi_step(pi, (float)speed->ref_rpm, (float)measured_rpm,
                                     (float)SKY_SPEED_PERIOD_US / 1000000.0f);
    speed->request_pm = (uint16_t)(output + 0.5f);
    speed->limited = pi->limited;
}
