#ifndef SKY_SPEED_CONFIG_H
#define SKY_SPEED_CONFIG_H

/* V0.6 架空台架初值，单位为电机轴 rpm 和 PWM 千分比。需按反馈与负载实测整定。 */
#define SKY_SPEED_TARGET_RPM        2000u
#define SKY_SPEED_MAX_RPM           3000u
#define SKY_SPEED_PERIOD_US        10000u
#define SKY_SPEED_RAMP_RPM            50u  /* 每个控制周期，升降均适用 */
#define SKY_SPEED_KP                0.01f  /* ‰ / rpm */
#define SKY_SPEED_KI                0.08f  /* ‰ / (rpm · s) */
#define SKY_SPEED_MAX_PM              80u  /* 仲裁另有独立的 80‰ 硬上限 */
#define SKY_SPEED_RISE_PM              2u  /* 每 10 ms 最多增加 2‰ */
#define SKY_SPEED_START_MAX_PM        60u  /* 等待反馈时不进行积分 */
#define SKY_SPEED_START_TIMEOUT_MS   600u
/* P02.4 固定低，TC264 按 REVERSE=0 接收。按实测 DIROUT 核对。 */
#define SKY_SPEED_EXPECT_REVERSE       1

#if SKY_SPEED_MAX_RPM == 0 || SKY_SPEED_MAX_RPM > 65535u || SKY_SPEED_TARGET_RPM > SKY_SPEED_MAX_RPM || \
    SKY_SPEED_RAMP_RPM == 0 || SKY_SPEED_RAMP_RPM > 65535u || SKY_SPEED_RISE_PM == 0 || \
    SKY_SPEED_RISE_PM > SKY_SPEED_START_MAX_PM || SKY_SPEED_START_MAX_PM > SKY_SPEED_MAX_PM || \
    SKY_SPEED_MAX_PM > 1000u || SKY_SPEED_START_TIMEOUT_MS == 0 || SKY_SPEED_START_TIMEOUT_MS > 4294967u
#error "Invalid speed reference, ramp or output limit"
#endif
#if SKY_SPEED_EXPECT_REVERSE != 0 && SKY_SPEED_EXPECT_REVERSE != 1
#error "Invalid speed feedback direction"
#endif

#endif
