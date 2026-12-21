#include "sky_test.h"

#include "code/app/sky_test_mode.h"

/* 上电基准取 1 s：验证时间表只看“距上电多久”，不依赖时钟从 0 开始 */
#define T0_US 1000000u

#if SKY_TEST_MODE != SKY_TEST_MODE_TRACK

typedef struct {
    uint32_t ms;      /* 距上电的时间 */
    uint8_t  enable;  /* 期望的出力请求 */
    int16_t  duty;    /* 期望的油门千分比 */
    uint8_t  dir;     /* 期望的方向电平 */
} point_t;

/* 按时间表逐点核对开环模式：出力请求、油门、方向、闭环标志为 0 */
static void check_points(const point_t *pts, int n)
{
    sky_test_mode_t m;
    sky_gate_req_t  req;
    sky_gate_fb_t   fb;
    int             i;

    fb.speed_valid = 1u;
    fb.speed       = 0;
    sky_test_mode_init(&m, T0_US, 0);

    for (i = 0; i < n; i++)
    {
        uint32_t now = T0_US + pts[i].ms * 1000u;

        fb.t_us = now;
        sky_test_mode_step(&m, now, &fb, &req);
        CHECKV(req.enable == pts[i].enable, "出力请求不符", req.enable * 1000 + pts[i].enable);
        CHECKV(req.duty_pm == pts[i].duty, "油门不符", req.duty_pm);
        CHECKV(req.dir_level == pts[i].dir, "方向电平不符", req.dir_level);
        CHECKV(req.closed_loop == 0u, "开环模式闭环标志应为 0", req.closed_loop);
    }
}

#endif /* SKY_TEST_MODE != SKY_TEST_MODE_TRACK */

#if SKY_TEST_MODE == SKY_TEST_MODE_TRACK

/* TRACK：目标按时间表抬升，油门来自 PI；流程结束后积分清零 */
static void run(void)
{
    sky_test_mode_t m;
    sky_gate_req_t  req;
    sky_gate_fb_t   fb;
    int16_t         duty_prev;
    int16_t         duty_now;

    fb.speed_valid = 1u;
    fb.speed       = 0;
    fb.t_us        = T0_US;
    sky_test_mode_init(&m, T0_US, 0);

    sky_test_mode_step(&m, T0_US + 2990u * 1000u, &fb, &req);
    CHECK(req.enable == 0u, "静置期不应请求出力");
    CHECK(req.closed_loop == 0u, "静置期闭环标志应为 0");
    CHECK(m.pi.integ == 0.0f, "静置期积分应为 0");

    sky_test_mode_step(&m, T0_US + 3000u * 1000u, &fb, &req);
    CHECK(req.enable == 1u, "3 s 起应请求出力");
    CHECK(req.closed_loop == 1u, "TRACK 出力时闭环标志应为 1");
    CHECKV(req.duty_pm == 0, "目标从 0 缓升，起步油门应为 0", req.duty_pm);

    duty_prev = req.duty_pm;
    sky_test_mode_step(&m, T0_US + 3500u * 1000u, &fb, &req);
    duty_now = req.duty_pm;
    printf("  3.5 s：目标 %.0f Hz，油门 %d‰\n", m.target, duty_now);
    CHECKV(m.target > 2999.0f, "第一段目标应为 3000", (long)m.target);
    CHECK(duty_now > duty_prev, "转速为 0 时积分应使油门逐步加大");

    sky_test_mode_step(&m, T0_US + 6990u * 1000u, &fb, &req);
    CHECKV(m.target > 2999.0f, "第一段保持期目标应为 3000", (long)m.target);

    sky_test_mode_step(&m, T0_US + 7500u * 1000u, &fb, &req);
    printf("  7.5 s：目标 %.0f Hz，油门 %d‰\n", m.target, req.duty_pm);
    CHECKV(m.target > 5999.0f, "第二段目标应为 6000", (long)m.target);
    CHECK(req.enable == 1u, "第二段应请求出力");

    sky_test_mode_step(&m, T0_US + 10999u * 1000u, &fb, &req);
    CHECK(req.enable == 1u, "第二段结束前应请求出力");

    sky_test_mode_step(&m, T0_US + 11000u * 1000u, &fb, &req);
    CHECK(req.enable == 0u, "流程结束后不应再请求出力");
    CHECK(req.duty_pm == 0, "流程结束后油门应为 0");
    CHECK(req.closed_loop == 0u, "流程结束后闭环标志应为 0");
    CHECK(m.pi.integ == 0.0f, "流程结束后积分应清零");
}

#elif SKY_TEST_MODE == SKY_TEST_MODE_RAMP

static void run(void)
{
    const point_t pts[] = {
        {0u, 0u, 0, 0u},     {999u, 0u, 0, 0u},     {1000u, 0u, 0, 1u},
        {2990u, 0u, 0, 1u},  {3000u, 1u, 0, 1u},    {4000u, 1u, 40, 1u},
        {5000u, 1u, 80, 1u}, {8990u, 1u, 80, 1u},   {9500u, 1u, 60, 1u},
        {10500u, 1u, 20, 1u},{10999u, 1u, 0, 1u},   {11000u, 0u, 0, 1u},
        {60000u, 0u, 0, 1u},
    };

    check_points(pts, (int)(sizeof(pts) / sizeof(pts[0])));
}

#elif SKY_TEST_MODE == SKY_TEST_MODE_STEPS

static void run(void)
{
    const point_t pts[] = {
        {0u, 0u, 0, 0u},      {1999u, 0u, 0, 1u},   {2000u, 1u, 0, 1u},
        {2199u, 1u, 49, 1u},  {2200u, 1u, 50, 1u},  {3999u, 1u, 50, 1u},
        {4000u, 1u, 50, 1u},  {4100u, 1u, 75, 1u},  {5800u, 1u, 100, 1u},
        {17000u, 1u, 400, 1u},{17999u, 1u, 400, 1u},{18000u, 0u, 0, 1u},
        {40000u, 0u, 0, 1u},
    };

    check_points(pts, (int)(sizeof(pts) / sizeof(pts[0])));
}

#else /* SKY_TEST_MODE_FIX */

static void run(void)
{
    const point_t pts[] = {
        {0u, 0u, 0, 0u},      {2999u, 0u, 0, 1u},   {3000u, 1u, 100, 1u},
        {7999u, 1u, 100, 1u}, {8000u, 0u, 0, 1u},   {30000u, 0u, 0, 1u},
    };

    check_points(pts, (int)(sizeof(pts) / sizeof(pts[0])));
}

#endif

int main(void)
{
    printf("test_test_mode\n");
    run();
    return sky_test_result();
}
