#include "code/app/sky_test_mode.h"

#include "code/common/sky_stamp.h"

#if SKY_TEST_MODE == SKY_TEST_MODE_RAMP

static int16_t ramp_duty(uint32_t t_ms, uint8_t *active)
{
    *active = 0u;
    if (t_ms < SKY_TEST_WAIT_MS)
    {
        return 0;
    }
    *active = 1u;
    t_ms -= SKY_TEST_WAIT_MS;
    if (t_ms < SKY_TEST_RAMP_UP_MS)
    {
        return (int16_t)((uint32_t)SKY_TEST_TARGET_PML * t_ms
                         / SKY_TEST_RAMP_UP_MS);
    }
    t_ms -= SKY_TEST_RAMP_UP_MS;
    if (t_ms < SKY_TEST_HOLD_MS)
    {
        return SKY_TEST_TARGET_PML;
    }
    t_ms -= SKY_TEST_HOLD_MS;
    if (t_ms < SKY_TEST_RAMP_DN_MS)
    {
        return (int16_t)((uint32_t)SKY_TEST_TARGET_PML * (SKY_TEST_RAMP_DN_MS - t_ms)
                         / SKY_TEST_RAMP_DN_MS);
    }
    *active = 0u;
    return 0;
}

#endif /* SKY_TEST_MODE == SKY_TEST_MODE_RAMP */

#if SKY_TEST_MODE == SKY_TEST_MODE_STEPS

static int16_t steps_duty(uint32_t t_ms, uint8_t *active)
{
    const uint32_t seg_ms = SKY_TEST_STEP_RAMP_MS + SKY_TEST_STEP_HOLD_MS;
    const uint32_t levels = SKY_TEST_STEP_MAX_PML / SKY_TEST_STEP_PML;
    uint32_t       level;
    uint32_t       within;

    *active = 0u;
    if (t_ms < SKY_TEST_STEPS_WAIT_MS)
    {
        return 0;
    }
    t_ms -= SKY_TEST_STEPS_WAIT_MS;
    level = t_ms / seg_ms;
    if (level >= levels)
    {
        return 0;
    }
    *active = 1u;
    within = t_ms % seg_ms;
    if (within < SKY_TEST_STEP_RAMP_MS)
    {
        return (int16_t)(level * SKY_TEST_STEP_PML
                         + (uint32_t)SKY_TEST_STEP_PML * within / SKY_TEST_STEP_RAMP_MS);
    }
    return (int16_t)((level + 1u) * SKY_TEST_STEP_PML);
}

#endif /* SKY_TEST_MODE == SKY_TEST_MODE_STEPS */

#if SKY_TEST_MODE == SKY_TEST_MODE_FIX

static int16_t fix_duty(uint32_t t_ms, uint8_t *active)
{
    *active = 0u;
    if ((t_ms >= SKY_TEST_FIX_WAIT_MS)
        && (t_ms < SKY_TEST_FIX_WAIT_MS + SKY_TEST_FIX_HOLD_MS))
    {
        *active = 1u;
        return SKY_TEST_FIX_PML;
    }
    return 0;
}

#endif /* SKY_TEST_MODE == SKY_TEST_MODE_FIX */

#if SKY_TEST_MODE == SKY_TEST_MODE_TRACK

static float track_target(uint32_t t_ms, uint8_t *active)
{
    *active = 0u;
    if (t_ms < SKY_TEST_TRACK_WAIT_MS)
    {
        return 0.0f;
    }
    *active = 1u;
    t_ms -= SKY_TEST_TRACK_WAIT_MS;
    if (t_ms < SKY_TEST_TRACK_STEP1_MS)
    {
        if (t_ms < SKY_TEST_TRACK_RAMP_MS)
        {
            return SKY_TEST_TRACK_TARGET1 * (float)t_ms / (float)SKY_TEST_TRACK_RAMP_MS;
        }
        return SKY_TEST_TRACK_TARGET1;
    }
    t_ms -= SKY_TEST_TRACK_STEP1_MS;
    if (t_ms < SKY_TEST_TRACK_STEP2_MS)
    {
        if (t_ms < SKY_TEST_TRACK_RAMP_MS)
        {
            return SKY_TEST_TRACK_TARGET1
                   + (SKY_TEST_TRACK_TARGET2 - SKY_TEST_TRACK_TARGET1)
                     * (float)t_ms / (float)SKY_TEST_TRACK_RAMP_MS;
        }
        return SKY_TEST_TRACK_TARGET2;
    }
    *active = 0u;
    return 0.0f;
}

static const sky_speed_pi_cfg_t s_track_pi_default = {
    SKY_TEST_TRACK_KP,
    SKY_TEST_TRACK_KI,
    0.0f,
    (float)SKY_TEST_TRACK_DUTY_MAX,
    0.0f,
    (float)SKY_TEST_TRACK_DUTY_MAX
};

#endif /* SKY_TEST_MODE == SKY_TEST_MODE_TRACK */

void sky_test_mode_init(sky_test_mode_t *m, uint32_t now_us,
                        const sky_speed_pi_cfg_t *pi_cfg)
{
    m->t0_us     = now_us;
    m->t_last_us = now_us;
    m->target    = 0.0f;

#if SKY_TEST_MODE == SKY_TEST_MODE_TRACK
    sky_speed_pi_init(&m->pi, (pi_cfg != 0) ? pi_cfg : &s_track_pi_default);
#else
    {
        /* 非 TRACK 模式不跑速度环，配置置零即可 */
        const sky_speed_pi_cfg_t idle = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

        (void)pi_cfg;
        sky_speed_pi_init(&m->pi, &idle);
    }
#endif
}

void sky_test_mode_step(sky_test_mode_t *m, uint32_t now_us,
                        const sky_gate_fb_t *fb, sky_gate_req_t *req)
{
    uint32_t elapsed_ms = sky_age_us(now_us, m->t0_us) / 1000u;
    uint8_t  active     = 0u;
    int16_t  duty       = 0;

    req->dir_level = (elapsed_ms >= SKY_TEST_DIR_AT_MS) ? SKY_TEST_DIR_LEVEL : 0u;

#if SKY_TEST_MODE == SKY_TEST_MODE_TRACK
    m->target = track_target(elapsed_ms, &active);
    if (active != 0u)
    {
        uint32_t dt_us = sky_age_us(now_us, m->t_last_us);
        float    duty_f;

        /* dt 封顶 100 ms：节拍被拖长时不让积分一步吃太多 */
        if (dt_us > 100000u)
        {
            dt_us = 100000u;
        }
        duty_f = sky_speed_pi_step(&m->pi, m->target, (float)fb->speed,
                                   (float)dt_us * 1.0e-6f);
        duty = (int16_t)(duty_f + 0.5f);
        req->closed_loop = 1u;
    }
    else
    {
        sky_speed_pi_reset(&m->pi);
        req->closed_loop = 0u;
    }
#elif SKY_TEST_MODE == SKY_TEST_MODE_RAMP
    (void)fb;
    duty = ramp_duty(elapsed_ms, &active);
    req->closed_loop = 0u;
#elif SKY_TEST_MODE == SKY_TEST_MODE_STEPS
    (void)fb;
    duty = steps_duty(elapsed_ms, &active);
    req->closed_loop = 0u;
#else
    (void)fb;
    duty = fix_duty(elapsed_ms, &active);
    req->closed_loop = 0u;
#endif

    req->enable  = active;
    req->duty_pm = duty;
    m->t_last_us = now_us;
}
