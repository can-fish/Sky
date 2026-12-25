#ifndef SKY_HEADING_CTRL_CONFIG_H
#define SKY_HEADING_CTRL_CONFIG_H

/* 地面直行台架初值。启用前核对车头轴、车轮前进方向及舵机左右方向。 */
#define SKY_HCTRL_HOLD_CURRENT 0
#define SKY_HCTRL_FIXED        1
#ifndef SKY_HCTRL_ENABLED
#define SKY_HCTRL_ENABLED 0
#endif
#ifndef SKY_HCTRL_MODE
#define SKY_HCTRL_MODE SKY_HCTRL_HOLD_CURRENT
#endif
#ifndef SKY_HCTRL_TARGET_CDEG
#define SKY_HCTRL_TARGET_CDEG 0
#endif

#define SKY_HCTRL_KP              15.0f  /* ‰/° */
#define SKY_HCTRL_KD               1.5f  /* ‰/(°/s) */
#define SKY_HCTRL_DEADBAND_CDEG    100
#define SKY_HCTRL_MAX_ERROR_CDEG  4500
#define SKY_HCTRL_MAX_PM           300
#define SKY_HCTRL_STEP_PM           15   /* 一次 10 ms 控制节拍 */
#define SKY_HCTRL_MIN_MM_S        1200u
#define SKY_HCTRL_RELEASE_MS       500u
#define SKY_HCTRL_COAST_MS        2500u  /* 自最近一次采纳 GPS 航向起算 */

#if (SKY_HCTRL_ENABLED != 0 && SKY_HCTRL_ENABLED != 1) || \
    (SKY_HCTRL_MODE != SKY_HCTRL_HOLD_CURRENT && SKY_HCTRL_MODE != SKY_HCTRL_FIXED)
#error "Invalid heading control mode"
#endif
#if SKY_HCTRL_DEADBAND_CDEG < 0 || SKY_HCTRL_DEADBAND_CDEG >= SKY_HCTRL_MAX_ERROR_CDEG || \
    SKY_HCTRL_MAX_ERROR_CDEG >= 18000 || SKY_HCTRL_STEP_PM <= 0 || \
    SKY_HCTRL_STEP_PM > SKY_HCTRL_MAX_PM || SKY_HCTRL_MAX_PM > 1000 || SKY_HCTRL_MIN_MM_S == 0
#error "Invalid heading control limits"
#endif

#endif
