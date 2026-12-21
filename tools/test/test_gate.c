#include "sky_test.h"

#include "code/safety/sky_gate.h"

/* 默认配置：油门上限 500‰，每周期最多加 50‰，停稳 150 Hz 以下保持 300 ms */
static const sky_gate_cfg_t s_cfg = {500u, 50u, 150u, 300u, 100u};

static void fb_set(sky_gate_fb_t *fb, uint32_t now_us, int speed, int valid)
{
    fb->speed_valid = (uint8_t)valid;
    fb->speed       = (int16_t)speed;
    fb->t_us        = now_us;
}

static void req_set(sky_gate_req_t *req, int enable, int duty, int dir, int closed)
{
    req->enable      = (uint8_t)enable;
    req->duty_pm     = (int16_t)duty;
    req->dir_level   = (uint8_t)dir;
    req->closed_loop = (uint8_t)closed;
}

/* 1 未请求出力：油门 0 */
static void case_disabled(void)
{
    sky_gate_t      g;
    sky_gate_req_t  req;
    sky_gate_fb_t   fb;
    sky_gate_out_t  out;

    req_set(&req, 0, 100, 0, 0);
    fb_set(&fb, 1000000u, 0, 1);
    sky_gate_init(&g, &s_cfg, 0u);
    sky_gate_eval(&g, &req, &fb, 1000000u, &out);

    CHECK(out.enable == 0u, "未请求出力时 enable 应为 0");
    CHECK(out.duty_pm == 0u, "未请求出力时油门应为 0");
    CHECK(out.reason == SKY_GATE_DISABLED, "原因码应为 DISABLED");
}

/* 3/4 限幅与加大时限速；减小不限速 */
static void case_limit_and_slew(void)
{
    sky_gate_t      g;
    sky_gate_req_t  req;
    sky_gate_fb_t   fb;
    sky_gate_out_t  out;
    uint32_t        now = 1000000u;
    int             i;

    sky_gate_init(&g, &s_cfg, 0u);
    req_set(&req, 1, 100, 0, 0);
    fb_set(&fb, now, 0, 1);

    sky_gate_eval(&g, &req, &fb, now, &out);
    CHECKV(out.duty_pm == 50u, "从 0 请求 100：第一周期只能到 50", out.duty_pm);
    CHECK(out.reason == SKY_GATE_LIMITED, "被限速时原因码应为 LIMITED");

    now += 10000u;
    fb_set(&fb, now, 0, 1);
    sky_gate_eval(&g, &req, &fb, now, &out);
    CHECKV(out.duty_pm == 100u, "第二周期应到 100", out.duty_pm);
    CHECK(out.reason == SKY_GATE_OK, "追上请求后原因码应为 OK");

    req_set(&req, 1, 900, 0, 0);
    for (i = 0; i < 12; i++)
    {
        now += 10000u;
        fb_set(&fb, now, 0, 1);
        sky_gate_eval(&g, &req, &fb, now, &out);
    }
    CHECKV(out.duty_pm == 500u, "请求 900 应被夹到上限 500", out.duty_pm);
    CHECK(out.reason == SKY_GATE_LIMITED, "超上限时原因码应为 LIMITED");

    req_set(&req, 1, 0, 0, 0);
    now += 10000u;
    fb_set(&fb, now, 0, 1);
    sky_gate_eval(&g, &req, &fb, now, &out);
    CHECKV(out.duty_pm == 0u, "减小油门不限速，应直接到 0", out.duty_pm);
    CHECK(out.reason == SKY_GATE_OK, "减小油门时原因码应为 OK");
}

/* 2 闭环时转速数据过期：油门 0 */
static void case_stale_closed_loop(void)
{
    sky_gate_t      g;
    sky_gate_req_t  req;
    sky_gate_fb_t   fb;
    sky_gate_out_t  out;
    uint32_t        now = 1000000u;

    sky_gate_init(&g, &s_cfg, 0u);
    req_set(&req, 1, 100, 0, 1);

    fb_set(&fb, now - 200000u, 0, 1);     /* 200 ms 前的数据，超过 100 ms 上限 */
    sky_gate_eval(&g, &req, &fb, now, &out);
    CHECK(out.duty_pm == 0u, "闭环数据过期时油门应为 0");
    CHECK(out.enable == 0u, "闭环数据过期时不应出力");
    CHECK(out.reason == SKY_GATE_STALE, "原因码应为 STALE");

    fb_set(&fb, now, 0, 1);
    sky_gate_eval(&g, &req, &fb, now, &out);
    CHECK(out.duty_pm == 50u, "数据新鲜后恢复出力（第一周期受限速）");

    req_set(&req, 1, 100, 0, 0);          /* 开环不看数据新鲜度 */
    fb_set(&fb, now - 200000u, 0, 0);
    now += 10000u;
    sky_gate_eval(&g, &req, &fb, now, &out);
    CHECK(out.duty_pm == 100u, "开环时数据过期不影响出力");
}

/* 5 没有转速数据：请求换向后先归零，保持 300 ms 后才换向 */
static void case_dir_change_without_feedback(void)
{
    sky_gate_t      g;
    sky_gate_req_t  req;
    sky_gate_fb_t   fb;
    sky_gate_out_t  out;
    uint32_t        now = 1000000u;
    uint32_t        t_zero;
    uint32_t        t_flip = 0u;
    int             i;

    sky_gate_init(&g, &s_cfg, 0u);
    req_set(&req, 1, 100, 0, 0);
    for (i = 0; i < 3; i++)
    {
        fb_set(&fb, now, 0, 0);
        sky_gate_eval(&g, &req, &fb, now, &out);
        now += 10000u;
    }
    CHECKV(out.duty_pm == 100u, "换向前应在正常出力", out.duty_pm);

    req_set(&req, 1, 100, 1, 0);          /* 请求换向 */
    fb_set(&fb, now, 0, 0);
    sky_gate_eval(&g, &req, &fb, now, &out);
    CHECK(out.duty_pm == 0u, "请求换向的第一周期油门应归零");
    CHECK(out.dir_level == 0u, "第一周期不应换向");
    CHECK(out.reason == SKY_GATE_WAIT_STOP, "原因码应为 WAIT_STOP");

    now += 10000u;
    t_zero = now;
    for (i = 0; i < 60; i++)
    {
        fb_set(&fb, now, 0, 0);
        sky_gate_eval(&g, &req, &fb, now, &out);
        if (out.dir_level == 1u)
        {
            t_flip = now;
            break;
        }
        CHECK(out.duty_pm == 0u, "等待停稳期间不应出力");
        now += 10000u;
    }
    printf("  换向发生在油门归零后 %lu ms\n", (unsigned long)((t_flip - t_zero) / 1000u));
    CHECK(t_flip != 0u, "最终应完成换向");
    CHECK((t_flip - t_zero) >= 300000u, "换向不应早于 300 ms");
    CHECK((t_flip - t_zero) <= 320000u, "换向不应晚于 320 ms");
    CHECKV(out.duty_pm == 50u, "换向后油门从 0 重新缓升", out.duty_pm);
}

/* 5 有转速数据：轮子还在转就一直不换向，停稳后才换 */
static void case_dir_change_with_feedback(void)
{
    sky_gate_t      g;
    sky_gate_req_t  req;
    sky_gate_fb_t   fb;
    sky_gate_out_t  out;
    uint32_t        now = 1000000u;
    int             i;

    sky_gate_init(&g, &s_cfg, 0u);
    req_set(&req, 1, 100, 1, 1);

    for (i = 0; i < 50; i++)
    {
        fb_set(&fb, now, 5000, 1);        /* 轮子仍在高速转 */
        sky_gate_eval(&g, &req, &fb, now, &out);
        now += 10000u;
    }
    CHECK(out.dir_level == 0u, "转速很高时不得换向");
    CHECK(out.duty_pm == 0u, "转速很高时油门应为 0");
    CHECK(out.reason == SKY_GATE_WAIT_STOP, "原因码应为 WAIT_STOP");

    for (i = 0; i < 35; i++)
    {
        fb_set(&fb, now, 0, 1);           /* 已停稳 */
        sky_gate_eval(&g, &req, &fb, now, &out);
        now += 10000u;
    }
    CHECK(out.dir_level == 1u, "停稳保持足够时间后应换向");
    CHECK(out.duty_pm > 0u, "换向后应恢复出力");
}

int main(void)
{
    printf("test_gate\n");
    case_disabled();
    case_limit_and_slew();
    case_stale_closed_loop();
    case_dir_change_without_feedback();
    case_dir_change_with_feedback();
    return sky_test_result();
}
