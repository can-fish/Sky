/* 假电机闭环仿真：与实车共用同一份 TRACK 测试模式、速度 PI 与安全检查。
 * 三组 PI 参数跟同一条目标转速曲线；第二段保持中途给电机加 0.6 s 负载
 * （相当于轻捏轮子），看三组参数受扰动后的表现。输出 CSV 供 plot_sim.py 画图。
 * 用法：sim_motor <输出目录> */
#include "code/app/sky_test_mode.h"

#include "code/safety/sky_gate.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define DT_S          0.01f
#define N_TICKS       1200                       /* 12 s */
#define N_CASES       3
#define T0_US         5000000u

#define TICK_HZ       20000000.0f                /* 转速脉冲按 20 MHz 计数测周期 */
#define K_HZ_PER_PM   60.0f                      /* 每 1‰ 油门对应的稳态转速（Hz） */
#define TAU_RUN_S     0.15f                      /* 加油后的响应时间常数 */
#define TAU_BRAKE_S   0.08f                      /* 0 油门（刹车）下的停转时间常数 */
#define DUTY_DEAD_PM  40                         /* 低于此油门顶不过静摩擦，起不来 */
#define MIN_PULSE_HZ  30.0f                      /* 低于此频率视为没有脉冲 */
#define MAX_PULSE_HZ  32000.0f                   /* int16 能表示的上限 */

#define HOLD1_START_S 6.0f                       /* 第一段保持期 6–7 s（距上电） */
#define HOLD1_END_S   7.0f
#define HOLD2_START_S 10.0f                      /* 第二段保持期 10–11 s */
#define HOLD2_END_S   11.0f

#define LOAD_START_S  10.2f                      /* 加负载的时段（落在第二段保持期内） */
#define LOAD_END_S    10.8f
#define LOAD_HZ       1500.0f                    /* 负载相当于拉低 1500 Hz，约目标的四分之一 */

typedef struct {
    float    v;      /* 当前转速，Hz（带符号） */
    uint32_t seed;   /* 噪声序列 */
} plant_t;

typedef struct {
    float err1;      /* 第一段保持期平均相对误差，负 = 偏低 */
    float ptp1;      /* 第一段保持期峰峰值（相对目标） */
    float err2;      /* 第二段保持期平均相对误差 */
    float ptp2;      /* 第二段保持期峰峰值（相对目标） */
    float err2_end;  /* 负载撤去时的相对误差：是否已拉回目标 */
} metric_t;

static float s_target[N_TICKS];
static float s_speed[N_CASES][N_TICKS];
static float s_duty[N_CASES][N_TICKS];

static float noise(plant_t *p)
{
    p->seed = p->seed * 1664525u + 1013904223u;
    return (float)((p->seed >> 8) & 0xFFFFu) / 65535.0f - 0.5f;   /* [-0.5, 0.5] */
}

/* 一阶惯性电机 + 静摩擦死区 + 可选负载；方向电平为 1 时反转 */
static void plant_step(plant_t *p, uint16_t duty_pm, uint8_t dir_level,
                       float load_hz)
{
    float sign  = (dir_level != 0u) ? -1.0f : 1.0f;
    float v_cmd = sign * ((float)duty_pm * K_HZ_PER_PM - load_hz);   /* 负载总是阻碍转动 */
    float tau   = (duty_pm == 0u) ? TAU_BRAKE_S : TAU_RUN_S;

    if ((duty_pm > 0u) && (duty_pm < (uint16_t)DUTY_DEAD_PM)
        && ((float)fabs(p->v) < 100.0f))
    {
        /* 死区：油门太小顶不过静摩擦，只会慢慢停 */
        p->v -= p->v * DT_S / TAU_BRAKE_S;
    }
    else
    {
        p->v += (v_cmd - p->v) * DT_S / tau;
    }
}

/* 转速反馈：按脉冲周期量化，带 1% 噪声；台架阶段只取大小，不带方向 */
static int16_t measure(float v, float n)
{
    float f = (float)fabs(v) * (1.0f + 0.01f * n);
    float ticks;

    if (f < MIN_PULSE_HZ)
    {
        return 0;
    }
    ticks = floorf(TICK_HZ / f + 0.5f);
    if (ticks < 1.0f)
    {
        ticks = 1.0f;
    }
    f = TICK_HZ / ticks;
    if (f > MAX_PULSE_HZ)
    {
        f = MAX_PULSE_HZ;
    }
    return (int16_t)f;
}

/* 完整链路：转速反馈 → 测试模式 → 安全检查 → 电机，每 10 ms 一步 */
static void run_case(const sky_speed_pi_cfg_t *pi_cfg, int idx)
{
    sky_gate_cfg_t  gate_cfg;
    sky_test_mode_t mode;
    sky_gate_t      gate;
    sky_gate_req_t  req;
    sky_gate_fb_t   fb;
    sky_gate_out_t  out;
    plant_t         plant;
    uint32_t        now = T0_US;
    int             i;

    gate_cfg.duty_max_pm  = 500u;
    gate_cfg.duty_step_pm = 50u;
    gate_cfg.stop         = 150u;
    gate_cfg.settle_ms    = 300u;
    gate_cfg.stale_ms     = 100u;

    plant.v    = 0.0f;
    plant.seed = 12345u;
    sky_test_mode_init(&mode, now, pi_cfg);
    sky_gate_init(&gate, &gate_cfg, 0u);

    for (i = 0; i < N_TICKS; i++)
    {
        float t_s = (float)i * DT_S;
        float load = ((t_s >= LOAD_START_S) && (t_s < LOAD_END_S)) ? LOAD_HZ : 0.0f;

        now += (uint32_t)(DT_S * 1000000.0f);

        fb.speed_valid = 1u;
        fb.speed       = measure(plant.v, noise(&plant));
        fb.t_us        = now;

        sky_test_mode_step(&mode, now, &fb, &req);
        sky_gate_eval(&gate, &req, &fb, now, &out);

        plant_step(&plant, (out.enable != 0u) ? out.duty_pm : 0u, out.dir_level, load);

        if (idx == 0)
        {
            s_target[i] = mode.target;      /* 三组目标相同，只记一遍 */
        }
        s_speed[idx][i] = (float)fb.speed;
        s_duty[idx][i]  = (float)out.duty_pm;
    }
}

/* 一段保持期的统计：平均误差、峰峰值（均相对目标） */
static void hold_stats(const float *speed, float t_start, float t_end,
                       float target, float *err, float *ptp)
{
    float sum = 0.0f;
    float lo  = speed[(int)(t_start / DT_S)];
    float hi  = lo;
    int   n   = 0;
    int   i;

    for (i = 0; i < N_TICKS; i++)
    {
        float t = (float)i * DT_S;
        float v = speed[i];

        if ((t >= t_start) && (t < t_end))
        {
            sum += v;
            if (v < lo)
            {
                lo = v;
            }
            if (v > hi)
            {
                hi = v;
            }
            n++;
        }
    }

    *err = ((sum / (float)n) - target) / target;
    *ptp = (hi - lo) / target;
}

static void metrics(const float *speed, metric_t *m)
{
    int i_end = (int)(LOAD_END_S / DT_S);       /* 负载撤去的那一刻 */

    hold_stats(speed, HOLD1_START_S, HOLD1_END_S, SKY_TEST_TRACK_TARGET1,
               &m->err1, &m->ptp1);
    hold_stats(speed, HOLD2_START_S, HOLD2_END_S, SKY_TEST_TRACK_TARGET2,
               &m->err2, &m->ptp2);
    m->err2_end = (speed[i_end] - SKY_TEST_TRACK_TARGET2) / SKY_TEST_TRACK_TARGET2;
}

static int expect(int cond, const char *what)
{
    if (!cond)
    {
        printf("  与预期不符：%s\n", what);
        return 1;
    }
    return 0;
}

static int write_csv(const char *dir)
{
    char  path[1024];
    FILE *f;
    int   i;

    snprintf(path, sizeof(path), "%s/sim_track.csv", dir);
    f = fopen(path, "w");
    if (f == NULL)
    {
        printf("无法写出 %s\n", path);
        return 1;
    }
    fprintf(f, "t_s,target_hz,speed_p_only,speed_kp_ki,speed_kp_big,"
               "duty_p_only,duty_kp_ki,duty_kp_big\n");
    for (i = 0; i < N_TICKS; i++)
    {
        fprintf(f, "%.2f,%.1f,%.1f,%.1f,%.1f,%.0f,%.0f,%.0f\n",
                (float)i * DT_S, s_target[i],
                s_speed[0][i], s_speed[1][i], s_speed[2][i],
                s_duty[0][i], s_duty[1][i], s_duty[2][i]);
    }
    fclose(f);
    printf("已写出 %s\n", path);
    return 0;
}

int main(int argc, char **argv)
{
    const char         *dir = (argc > 1) ? argv[1] : ".";
    sky_speed_pi_cfg_t  cfg[N_CASES];
    const char         *name[N_CASES];
    metric_t            m[N_CASES];
    int                 bad = 0;
    int                 i;

    for (i = 0; i < N_CASES; i++)
    {
        cfg[i].out_min = 0.0f;
        cfg[i].out_max = 400.0f;
        cfg[i].i_min   = 0.0f;
        cfg[i].i_max   = 400.0f;
    }
    cfg[0].kp = 0.2f;    cfg[0].ki = 0.0f;    name[0] = "只有 Kp";
    cfg[1].kp = 0.027f;  cfg[1].ki = 0.09f;  name[1] = "Kp + 合适的 Ki";
    cfg[2].kp = 0.6f;    cfg[2].ki = 0.09f;  name[2] = "Kp 过大";

    printf("假电机闭环仿真：目标 %.0f Hz → %.0f Hz，每步 %.0f ms，共 %.0f s；",
           (double)SKY_TEST_TRACK_TARGET1, (double)SKY_TEST_TRACK_TARGET2,
           (double)(DT_S * 1000.0f), (double)(N_TICKS * DT_S));
    printf("%.1f–%.1f s 加负载 %.0f Hz\n", (double)LOAD_START_S, (double)LOAD_END_S,
           (double)LOAD_HZ);
    printf("参数\t一段误差\t一段波动\t二段误差\t二段波动\t负载撤去时偏差\n");

    for (i = 0; i < N_CASES; i++)
    {
        run_case(&cfg[i], i);
        metrics(s_speed[i], &m[i]);
        printf("%s\t%+.1f%%\t\t%.1f%%\t\t%+.1f%%\t\t%.1f%%\t\t%+.1f%%\n", name[i],
               m[i].err1 * 100.0f, m[i].ptp1 * 100.0f,
               m[i].err2 * 100.0f, m[i].ptp2 * 100.0f, m[i].err2_end * 100.0f);
    }

    /* 只有 Kp：两段都追不上目标 */
    bad += expect(m[0].err1 < -0.03f, "只有 Kp 时第一段应明显偏低");
    bad += expect(m[0].err2 < -0.03f, "只有 Kp 时第二段应明显偏低");
    /* Kp + 合适的 Ki：平稳跟住目标，受扰动后能自己拉回来 */
    bad += expect((m[1].err1 > -0.01f) && (m[1].err1 < 0.01f), "Kp+Ki 时第一段误差应小于 1%");
    bad += expect(m[1].ptp1 < 0.02f, "Kp+Ki 时第一段波动应小于 2%");
    bad += expect((m[1].err2_end > -0.03f) && (m[1].err2_end < 0.03f),
                  "Kp+Ki 时负载撤去前应已拉回目标 3% 以内");
    /* Kp 加过头：即使没有扰动也持续忽快忽慢 */
    bad += expect(m[2].ptp2 > 0.10f, "Kp 过大时第二段应忽快忽慢");
    bad += expect(m[2].ptp1 > m[1].ptp1 * 5.0f, "Kp 过大时无扰动段的摆幅应远大于正常参数");

    bad += write_csv(dir);
    printf("%s\n", (bad == 0) ? "结果：全部符合预期" : "结果：有项目与预期不符");
    return (bad == 0) ? 0 : 1;
}
