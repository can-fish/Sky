#ifndef CAR_CODE_APP_SKY_BENCH_RUN_H
#define CAR_CODE_APP_SKY_BENCH_RUN_H

/*
 * 台架首次出力流程（app 层，阶段 0）：上电 → 静置 → 缓升 → 保持 →
 * 缓降 → 油门归零。单次执行后不再自动出力，断电重启才会再来一次。
 *
 * 仅限架空轮子使用：safety/ 仲裁器尚未建立，本流程绕过仲裁；
 * 全部出力经 code/actuator/sky_esc_gtm 的唯一执行出口（铁律 1）。
 * 使能由驱动板板载开关物理控制，本流程不含软件使能——上电前
 * 人工确认驱动板使能开关闭合、输入源已切到“用户 PWM”。
 */

/* ---------- 时序与目标（按台架情况调整） ---------- */
#define SKY_BENCH_WAIT_MS     (3000u)  /* 上电静置：油门 0，等驱动板就绪 */
#define SKY_BENCH_DIR_AT_MS   (1000u)  /* 静置期内翻方向：等 264 侧 1 ms 轮询就绪 */
#define SKY_BENCH_DIR_LEVEL   (1)      /* 方向电平：实测低 = 倒行向，翻 1 反转；回 0 恢复 */
#define SKY_BENCH_TARGET_PML  (80)     /* 目标油门千分比，80 = 8.0%，首测从低值开始 */
#define SKY_BENCH_RAMP_UP_MS  (2000u)  /* 0 → 目标 线性缓升 */
#define SKY_BENCH_HOLD_MS     (4000u)  /* 目标保持 */
#define SKY_BENCH_RAMP_DN_MS  (2000u)  /* 目标 → 0 线性缓降，结束油门归零 */

void sky_bench_run_init(void);   /* 含电调初始化（油门 0）与节拍基准 */

void sky_bench_run_poll(void);   /* 主循环空转调用，内部 10 ms 节流 */

#endif /* CAR_CODE_APP_SKY_BENCH_RUN_H */
