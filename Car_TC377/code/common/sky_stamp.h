#ifndef CAR_CODE_COMMON_SKY_STAMP_H
#define CAR_CODE_COMMON_SKY_STAMP_H

#include <stdint.h>

/*
 * 时间戳与新鲜度判定（架构 §4.1：每份数据带采集时间戳 + 序号；
 * §4.2：数据年龄上限为联调初值）。
 *
 * 时间基准：TC377 单调时钟（us，u32 自然回绕）。
 * 所有年龄计算一律走本文件的无符号回绕安全算法，禁止手写减法比较。
 */

/* ---------- 数据年龄上限（联调初值，架构 §4.2） ---------- */
#define SKY_AGE_CONTROL_MS    20u   /* 控制命令 / IMU 与融合状态 */
#define SKY_AGE_DECISION_MS   60u   /* 决策参考 */
#define SKY_AGE_VISION_MS     80u   /* 视觉，前向测距按工况单独设限 */
#define SKY_AGE_DRIVE_MS      60u   /* 电调状态 */

/* ---------- 回绕安全的年龄与新鲜度 ---------- */

/* now_us 与 t_us 同为 u32 单调钟，自然回绕下无符号减法即正确年龄 */
static inline uint32_t sky_age_us(uint32_t now_us, uint32_t t_us)
{
    return (uint32_t)(now_us - t_us);
}

/* 1 = 仍在限期内；0 = 已过期（调用方按架构 §4.3.3处理） */
static inline int sky_fresh_ms(uint32_t now_us, uint32_t t_us, uint32_t limit_ms)
{
    return sky_age_us(now_us, t_us) <= (limit_ms * 1000u);
}

#endif /* CAR_CODE_COMMON_SKY_STAMP_H */
