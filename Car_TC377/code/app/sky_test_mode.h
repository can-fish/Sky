#ifndef CAR_CODE_APP_SKY_TEST_MODE_H
#define CAR_CODE_APP_SKY_TEST_MODE_H

#include "code/control/sky_speed_pi.h"
#include "code/safety/sky_gate.h"

#include <stdint.h>

/*
 * 台架测试模式（app 层）：按上电后的时间表产生“出力请求”，经 safety/
 * 仲裁后才到执行器。本模块不碰任何引脚，时间由调用方传入，可在主机回放。
 *
 * 四种模式，编译时用 SKY_TEST_MODE 选择（默认 RAMP），每种只跑一遍：
 *   RAMP   静置 → 油门缓升到目标 → 保持 → 缓降 → 归零
 *   STEPS  静置 → 逐档升到上限（每档缓升后保持）→ 归零；
 *          一次上电压测出“占空比 → 转速”表
 *   FIX    静置 → 固定油门保持一段时间 → 归零
 *   TRACK  静置 → 目标转速分两段抬升 → 归零；油门由速度 PI 给出（闭环）
 *
 * 方向电平在 SKY_TEST_DIR_AT_MS 时刻由 0 变为 SKY_TEST_DIR_LEVEL；
 * 是否真的换向由 safety/ 的停稳互锁决定。
 */

#define SKY_TEST_MODE_RAMP   0u
#define SKY_TEST_MODE_STEPS  1u
#define SKY_TEST_MODE_FIX    2u
#define SKY_TEST_MODE_TRACK  3u

#ifndef SKY_TEST_MODE
#define SKY_TEST_MODE        SKY_TEST_MODE_RAMP
#endif

/* ---------- RAMP ---------- */
#define SKY_TEST_WAIT_MS       (3000u)  /* 上电静置：油门 0，等驱动板就绪 */
#define SKY_TEST_DIR_AT_MS     (1000u)  /* 静置期内请求换方向 */
#define SKY_TEST_DIR_LEVEL     (1u)     /* 方向电平；0 = 上电默认方向 */
#define SKY_TEST_TARGET_PML    (80)     /* 目标油门千分比，首测从低值开始 */
#define SKY_TEST_RAMP_UP_MS    (2000u)  /* 0 → 目标 线性缓升 */
#define SKY_TEST_HOLD_MS       (4000u)  /* 目标保持 */
#define SKY_TEST_RAMP_DN_MS    (2000u)  /* 目标 → 0 线性缓降 */

/* ---------- STEPS ---------- */
#define SKY_TEST_STEPS_WAIT_MS   (2000u)
#define SKY_TEST_STEP_PML        (50)     /* 每档增量，千分比 */
#define SKY_TEST_STEP_MAX_PML    (400)    /* 最高档，千分比 */
#define SKY_TEST_STEP_RAMP_MS    (200u)   /* 从上一档缓升到本档 */
#define SKY_TEST_STEP_HOLD_MS    (1800u)  /* 本档保持，记转速用 */

/* ---------- FIX ---------- */
#define SKY_TEST_FIX_WAIT_MS   (3000u)
#define SKY_TEST_FIX_PML       (100)
#define SKY_TEST_FIX_HOLD_MS   (5000u)

/* ---------- TRACK ----------
 * 转速单位与转速反馈一致（台架阶段 = SPDOUT 脉冲频率，Hz）。
 * Kp/Ki 是按“假电机”估出的起点：实车测得“每千分比油门对应多少 Hz”
 * 记作 K，真电机的假电机值记作 60，则两者同乘 60/K。 */
#define SKY_TEST_TRACK_WAIT_MS   (3000u)
#define SKY_TEST_TRACK_STEP1_MS  (4000u)
#define SKY_TEST_TRACK_STEP2_MS  (4000u)
#define SKY_TEST_TRACK_RAMP_MS   (500u)   /* 目标转速缓升时间 */
#define SKY_TEST_TRACK_TARGET1   (3000.0f)
#define SKY_TEST_TRACK_TARGET2   (6000.0f)
#define SKY_TEST_TRACK_KP        (0.027f)
#define SKY_TEST_TRACK_KI        (0.09f)
#define SKY_TEST_TRACK_DUTY_MAX  (400)

typedef struct {
    uint32_t       t0_us;      /* 上电基准时刻 */
    uint32_t       t_last_us;  /* 上一次 step 的时刻（TRACK 算 dt 用） */
    float          target;     /* TRACK 当前目标转速（观测用） */
    sky_speed_pi_t pi;         /* TRACK 模式的速度环 */
} sky_test_mode_t;

/* pi_cfg 仅 TRACK 使用；传 NULL 取 SKY_TEST_TRACK_KP/KI 默认值。
 * 运行中可改 m->pi.cfg（在线调参）。 */
void sky_test_mode_init(sky_test_mode_t *m, uint32_t now_us,
                        const sky_speed_pi_cfg_t *pi_cfg);

/* 每个控制周期调用一次；fb 在非 TRACK 模式下不使用。 */
void sky_test_mode_step(sky_test_mode_t *m, uint32_t now_us,
                        const sky_gate_fb_t *fb, sky_gate_req_t *req);

#endif /* CAR_CODE_APP_SKY_TEST_MODE_H */
