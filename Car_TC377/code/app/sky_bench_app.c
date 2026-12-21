#include "code/app/sky_bench_app.h"

#include "code/actuator/sky_esc_gtm.h"
#include "code/services/sky_tick.h"

/* ---------- 在线观测变量（OneEye 画曲线 / 在线改参数用，不参与逻辑） ---------- */
volatile float    g_sky_dbg_target_hz = 0.0f;
volatile int32_t  g_sky_dbg_speed_hz  = 0;
volatile int32_t  g_sky_dbg_duty_pm   = 0;
volatile uint32_t g_sky_dbg_tick      = 0u;
volatile uint8_t  g_sky_dbg_reason    = SKY_GATE_OK;

sky_test_mode_t g_sky_test_mode;

static sky_gate_t s_gate;

/* ---------- 安全检查配置（台架初值） ---------- */
#define SKY_BENCH_DUTY_MAX_PML   (500u)  /* 油门上限 50% */
#define SKY_BENCH_DUTY_STEP_PML  (50u)   /* 每 10 ms 最多加 5% */
#define SKY_BENCH_STOP_HZ        (150u)  /* 转速低于此值视为停稳 */
#define SKY_BENCH_SETTLE_MS      (500u)  /* 停稳需保持的时长，短于 1 s 的换向请求 */
#define SKY_BENCH_STALE_MS       (100u)  /* 转速数据年龄上限 */

void sky_bench_app_init(void)
{
    sky_gate_cfg_t cfg;

    /* 出口初始化先行：电调油门 0、方向电平 0，再放行其余模块 */
    sky_esc_gtm_init();
    sky_esc_gtm_speed_init();
    sky_tick_reset();

    cfg.duty_max_pm  = SKY_BENCH_DUTY_MAX_PML;
    cfg.duty_step_pm = SKY_BENCH_DUTY_STEP_PML;
    cfg.stop         = SKY_BENCH_STOP_HZ;
    cfg.settle_ms    = SKY_BENCH_SETTLE_MS;
    cfg.stale_ms     = SKY_BENCH_STALE_MS;
    sky_gate_init(&s_gate, &cfg, 0u);

    sky_test_mode_init(&g_sky_test_mode, sky_tick_now_us(), 0);
}

void sky_bench_app_poll(void)
{
    sky_gate_req_t  req;
    sky_gate_fb_t   fb;
    sky_gate_out_t  out;
    uint32_t        now_us;

    if (sky_tick_10ms_elapsed() == 0)
    {
        return;
    }
    now_us = sky_tick_now_us();

    /* 转速反馈 → 测试模式 → 安全检查 → 执行器（唯一出口 sky_esc_gtm_apply） */
    sky_esc_gtm_read_speed(&fb, now_us);
    sky_test_mode_step(&g_sky_test_mode, now_us, &fb, &req);
    sky_gate_eval(&s_gate, &req, &fb, now_us, &out);
    sky_esc_gtm_apply(&out);

    g_sky_dbg_target_hz = g_sky_test_mode.target;
    g_sky_dbg_speed_hz  = fb.speed;
    g_sky_dbg_duty_pm   = out.duty_pm;
    g_sky_dbg_reason    = out.reason;
    g_sky_dbg_tick++;
}
