#include "code/safety/sky_gate.h"

#include "code/common/sky_stamp.h"

static int32_t abs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

void sky_gate_init(sky_gate_t *g, const sky_gate_cfg_t *cfg,
                   uint8_t dir_level)
{
    g->cfg          = *cfg;
    g->last_duty_pm = 0u;
    g->dir_level    = dir_level;
    g->stop_seen    = 1u;     /* 上电油门为 0，从“已停稳”开始观察 */
    g->t_stop_us    = 0u;
}

void sky_gate_eval(sky_gate_t *g, const sky_gate_req_t *req,
                   const sky_gate_fb_t *fb, uint32_t now_us,
                   sky_gate_out_t *out)
{
    uint16_t duty   = 0u;
    uint8_t  reason = SKY_GATE_OK;
    uint8_t  fresh;
    uint8_t  settled;

    fresh = ((fb->speed_valid != 0u)
             && (sky_age_us(now_us, fb->t_us) <= g->cfg.stale_ms * 1000u))
            ? 1u : 0u;

    if (req->enable == 0u)
    {
        reason = SKY_GATE_DISABLED;
    }
    else if ((req->closed_loop != 0u) && (fresh == 0u))
    {
        reason = SKY_GATE_STALE;
    }
    else
    {
        int32_t step;

        duty = (req->duty_pm < 0) ? 0
               : ((req->duty_pm > (int16_t)g->cfg.duty_max_pm)
                  ? g->cfg.duty_max_pm : (uint16_t)req->duty_pm);
        if ((int32_t)duty != (int32_t)req->duty_pm)
        {
            reason = SKY_GATE_LIMITED;
        }

        step = (int32_t)duty - (int32_t)g->last_duty_pm;
        if (step > (int32_t)g->cfg.duty_step_pm)
        {
            duty   = (uint16_t)(g->last_duty_pm + g->cfg.duty_step_pm);
            reason = SKY_GATE_LIMITED;
        }
    }

    /* 停稳观察：以本周期之前的放行油门与当前转速为依据 */
    if (fresh)
    {
        if (abs32(fb->speed) < (int32_t)g->cfg.stop)
        {
            if (g->stop_seen == 0u)
            {
                g->stop_seen  = 1u;
                g->t_stop_us  = now_us;
            }
        }
        else
        {
            g->stop_seen = 0u;
        }
    }
    else if (g->last_duty_pm == 0u)
    {
        if (g->stop_seen == 0u)
        {
            g->stop_seen  = 1u;
            g->t_stop_us  = now_us;
        }
    }
    else
    {
        g->stop_seen = 0u;
    }

    settled = ((g->stop_seen != 0u)
               && (sky_age_us(now_us, g->t_stop_us)
                   >= g->cfg.settle_ms * 1000u)) ? 1u : 0u;

    /* 换向互锁 */
    if (req->dir_level != g->dir_level)
    {
        if (settled != 0u)
        {
            g->dir_level = req->dir_level;     /* 已停稳：换向 */
        }
        else
        {
            duty   = 0u;
            reason = SKY_GATE_WAIT_STOP;
        }
    }

    g->last_duty_pm = duty;

    out->enable    = ((reason == SKY_GATE_OK)
                      || (reason == SKY_GATE_LIMITED)) ? 1u : 0u;
    out->duty_pm   = duty;
    out->dir_level = g->dir_level;
    out->reason    = reason;
}
