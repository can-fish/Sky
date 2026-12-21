#ifndef CAR_CODE_APP_SKY_BENCH_APP_H
#define CAR_CODE_APP_SKY_BENCH_APP_H

#include "code/app/sky_test_mode.h"

#include <stdint.h>

/*
 * 台架应用（CPU0，10 ms 节拍）：把“转速反馈 → 测试模式 → 安全检查 →
 * 执行器”串成一条链，是 user/cpu0_main.c 默认调用的入口。
 * 架空轮子专用；使能由驱动板板载开关物理控制。
 *
 * 在线观测变量供调试器（OneEye）画曲线与在线改参数，不参与任何逻辑。
 */

/* 上电调用一次：电调油门 0、方向电平 0，安全检查与测试模式复位 */
void sky_bench_app_init(void);

/* 主循环空转调用，内部 10 ms 节流 */
void sky_bench_app_poll(void);

/* ---------- 在线观测 / 在线调参 ---------- */
extern volatile float    g_sky_dbg_target_hz;   /* 目标转速（仅 TRACK 模式非零） */
extern volatile int32_t  g_sky_dbg_speed_hz;    /* 实测转速，每秒脉冲数 */
extern volatile int32_t  g_sky_dbg_duty_pm;     /* 放行油门，千分比 */
extern volatile uint32_t g_sky_dbg_tick;        /* 10 ms 节拍计数 */
extern volatile uint8_t  g_sky_dbg_reason;      /* 安全检查原因码 SKY_GATE_* */

/* 测试模式状态放全局：TRACK 模式下可在线改 g_sky_test_mode.pi.cfg.kp / ki */
extern sky_test_mode_t g_sky_test_mode;

#endif /* CAR_CODE_APP_SKY_BENCH_APP_H */
