#include "sky_test.h"

#include "code/control/sky_speed_pi.h"

/* 一阶惯性“假电机”：dv/dt = (K*u - v) / tau，K = 60 Hz/‰ */
static float plant_step(float v, float u, float dt)
{
    const float k   = 60.0f;
    const float tau = 0.15f;

    return v + (k * u - v) * dt / tau;
}

static sky_speed_pi_cfg_t make_cfg(float kp, float ki)
{
    sky_speed_pi_cfg_t c;

    c.kp      = kp;
    c.ki      = ki;
    c.out_min = 0.0f;
    c.out_max = 400.0f;
    c.i_min   = 0.0f;
    c.i_max   = 400.0f;
    return c;
}

/* 只有 Kp：转速能追到目标附近，但稳定后始终差一截 */
static void case_p_only_leaves_gap(void)
{
    sky_speed_pi_cfg_t cfg = make_cfg(0.2f, 0.0f);
    sky_speed_pi_t     pi;
    float              v = 0.0f;
    int                i;

    sky_speed_pi_init(&pi, &cfg);
    for (i = 0; i < 400; i++)
    {
        v = plant_step(v, sky_speed_pi_step(&pi, 3000.0f, v, 0.01f), 0.01f);
    }
    printf("  只有 Kp=0.2：4 s 后转速 %.0f Hz（目标 3000）\n", v);
    CHECK(v < 3000.0f * 0.95f, "只有 P 应留下明显稳态误差");
    CHECK(v > 3000.0f * 0.80f, "只有 P 也应接近目标");
}

/* 加上 Ki：稳态误差被积分项补平 */
static void case_pi_removes_gap(void)
{
    sky_speed_pi_cfg_t cfg = make_cfg(0.027f, 0.09f);
    sky_speed_pi_t     pi;
    float              v = 0.0f;
    float              peak = 0.0f;
    int                i;

    sky_speed_pi_init(&pi, &cfg);
    for (i = 0; i < 400; i++)
    {
        float u = sky_speed_pi_step(&pi, 3000.0f, v, 0.01f);

        v = plant_step(v, u, 0.01f);
        if (v > peak)
        {
            peak = v;
        }
    }
    printf("  Kp=0.027 Ki=0.09：4 s 后转速 %.1f Hz，峰值 %.1f Hz\n", v, peak);
    CHECKV(v > 3000.0f * 0.99f, "PI 稳态误差应小于 1%（偏低）", v);
    CHECKV(v < 3000.0f * 1.01f, "PI 稳态误差应小于 1%（偏高）", v);
    CHECKV(peak < 3000.0f * 1.10f, "超调应小于 10%", peak);
}

/* 目标够不着（需要 500‰，上限 400‰）：油门顶到上限后积分不再累积；
 * 目标回落后油门立刻退出上限，没有被积压的积分拖着 */
static void case_anti_windup(void)
{
    sky_speed_pi_cfg_t cfg = make_cfg(0.027f, 0.09f);
    sky_speed_pi_t     pi;
    float              v = 0.0f;
    float              u = 0.0f;
    int                i;

    sky_speed_pi_init(&pi, &cfg);
    for (i = 0; i < 500; i++)
    {
        u = sky_speed_pi_step(&pi, 30000.0f, v, 0.01f);
        v = plant_step(v, u, 0.01f);
    }
    printf("  够不着的目标（30000 Hz）：油门 %.1f‰，积分 %.1f‰\n", u, pi.integ);
    CHECKV(u == 400.0f, "油门应停在上限 400‰", u);
    CHECKV(pi.integ <= 300.0f, "油门顶上限后积分应停住，不该涨到 400", pi.integ);
    CHECK(pi.integ > 0.0f, "顶上限之前积分应有累积");

    u = sky_speed_pi_step(&pi, 3000.0f, v, 0.01f);
    printf("  目标回落后第一步：油门 %.1f‰\n", u);
    CHECKV(u < 400.0f, "目标回落后油门应立即退出上限", u);
}

/* 复位清零积分；实测高于目标时油门不会低于下限 */
static void case_reset_and_clamp(void)
{
    sky_speed_pi_cfg_t cfg = make_cfg(0.2f, 0.5f);
    sky_speed_pi_t     pi;
    float              u;

    sky_speed_pi_init(&pi, &cfg);
    (void)sky_speed_pi_step(&pi, 500.0f, 0.0f, 0.01f);
    CHECK(pi.integ > 0.0f, "积分应已累积");
    sky_speed_pi_reset(&pi);
    CHECK(pi.integ == 0.0f, "复位后积分应为 0");

    u = sky_speed_pi_step(&pi, 1000.0f, 2000.0f, 0.01f);
    CHECKV(u == 0.0f, "油门不应低于下限 0", u);
}

int main(void)
{
    printf("test_speed_pi\n");
    case_p_only_leaves_gap();
    case_pi_removes_gap();
    case_anti_windup();
    case_reset_and_clamp();
    return sky_test_result();
}
