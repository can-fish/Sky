#ifndef SKY_WAYPOINT_CONFIG_H
#define SKY_WAYPOINT_CONFIG_H

/* 地面单航点初值。启用前完成航向闭环、车轮前进方向及舵机左右的实车标定。 */
#ifndef SKY_WP_ENABLED
#define SKY_WP_ENABLED 0
#endif

/* 编译期目标。坐标为十进制度 × 1e7，有效性与坐标数值无关。按实车场地填写。 */
#ifndef SKY_WP_TARGET_VALID
#define SKY_WP_TARGET_VALID 0
#endif
#ifndef SKY_WP_TARGET_LAT_E7
#define SKY_WP_TARGET_LAT_E7 0
#endif
#ifndef SKY_WP_TARGET_LON_E7
#define SKY_WP_TARGET_LON_E7 0
#endif

#define SKY_WP_ARRIVE_RADIUS_MM       3000u
#define SKY_WP_EXIT_RADIUS_MM         5000u
#define SKY_WP_CONFIRM_COUNT             3u
#define SKY_WP_MAX_DISTANCE_MM      500000u
#define SKY_WP_PERIOD_US             100000u
/* 起步阶段舵机回中直行，等待融合航向建立。时间或离起步点的直线距离任一超限即请求停车。 */
#define SKY_WP_START_TIMEOUT_MS       10000u
#define SKY_WP_START_MAX_TRAVEL_MM    15000u

#if (SKY_WP_ENABLED != 0 && SKY_WP_ENABLED != 1) || \
    (SKY_WP_TARGET_VALID != 0 && SKY_WP_TARGET_VALID != 1)
#error "Invalid waypoint enable flags"
#endif
#if SKY_WP_ARRIVE_RADIUS_MM == 0 || SKY_WP_ARRIVE_RADIUS_MM >= SKY_WP_EXIT_RADIUS_MM || \
    SKY_WP_EXIT_RADIUS_MM > SKY_WP_MAX_DISTANCE_MM || SKY_WP_CONFIRM_COUNT == 0 || \
    SKY_WP_CONFIRM_COUNT > 255 || SKY_WP_PERIOD_US == 0 || SKY_WP_START_TIMEOUT_MS == 0 || \
    SKY_WP_START_TIMEOUT_MS > 4294967u || SKY_WP_START_MAX_TRAVEL_MM == 0
#error "Invalid waypoint distances or limits"
#endif

#endif
