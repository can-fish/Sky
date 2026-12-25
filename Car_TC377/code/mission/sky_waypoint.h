#ifndef SKY_WAYPOINT_H
#define SKY_WAYPOINT_H

#include <stdint.h>
#include "code/control/sky_heading_ctrl.h"
#include "code/estimator/sky_geo.h"
#include "code/estimator/sky_gps.h"

/* 目标经纬度为十进制度 × 1e7。有效标志独立于坐标数值，原点也可以是合法航点。 */
typedef struct {
    int32_t lat_e7;
    int32_t lon_e7;
    uint8_t valid;
} sky_waypoint_target_t;

typedef enum {
    SKY_WP_OFF = 0, SKY_WP_WAIT_TARGET, SKY_WP_WAIT_GPS, SKY_WP_READY,
    SKY_WP_WAIT_HEADING, SKY_WP_NAVIGATING, SKY_WP_ARRIVE_CHECK, SKY_WP_ARRIVED, SKY_WP_INVALID
} sky_wp_state_t;

/* 当前未在自动导航的原因。NONE 表示正在按目标方位角行驶。 */
typedef enum {
    SKY_WP_REASON_NONE = 0,
    SKY_WP_REASON_DISABLED,
    SKY_WP_REASON_NO_TARGET,
    SKY_WP_REASON_TOO_FAR,
    SKY_WP_REASON_NO_GPS,
    SKY_WP_REASON_WAIT_START,
    SKY_WP_REASON_WAIT_HEADING,
    SKY_WP_REASON_MANUAL,
    SKY_WP_REASON_START_TIMEOUT,
    SKY_WP_REASON_START_TRAVEL,
    SKY_WP_REASON_GPS_LOST,
    SKY_WP_REASON_TARGET_CLEARED,
    SKY_WP_REASON_IMU_LOST,
    SKY_WP_REASON_NO_HEADING,
    SKY_WP_REASON_COAST_TIMEOUT,
    SKY_WP_REASON_LOW_SPEED,
    SKY_WP_REASON_LARGE_ERROR,
    SKY_WP_REASON_HEADING_LOST,
    SKY_WP_REASON_ARRIVING,
    SKY_WP_REASON_ARRIVED,
    SKY_WP_REASON_LEFT_ZONE
} sky_wp_reason_t;

typedef struct {
    const sky_gps_t *gps;
    sky_hctrl_state_t ctrl_state;    /* 航向闭环状态，AUTO 表示融合航向已建立并正在转向 */
    sky_hctrl_reason_t ctrl_reason;
    uint8_t running;                /* 应用处于 RUN 且无故障 */
    uint8_t manual;                 /* 任一方向键按下 */
} sky_wp_input_t;

typedef struct {
    sky_waypoint_target_t target;
    sky_geo_t geo;                   /* 最近一次由定位指向目标的解算 */
    sky_wp_state_t state;
    sky_wp_reason_t reason;
    uint32_t solutions;              /* 已完成的定位解算次数，每次新定位至多一次 */
    uint32_t solve_us;               /* 最近一次解算时刻 */
    uint32_t start_us;               /* 进入起步阶段的时刻 */
    uint32_t resume_us;              /* 手动松开后等待重新接管的起点 */
    uint32_t gps_seq;                /* 最近消费的定位序号 */
    int32_t start_lat_e7;            /* 起步时的定位 */
    int32_t start_lon_e7;
    int32_t fix_lat_e7;              /* 最近一次解算使用的定位 */
    int32_t fix_lon_e7;
    sky_waypoint_target_t seen;      /* 已被状态机接收的目标，用于识别外部改写 */
    uint8_t arrive_count;            /* 到达半径内的连续定位次数 */
    uint8_t enabled;
    uint8_t valid;                   /* 目标与定位有效，且距离在导航范围内 */
    uint8_t ready;                   /* 允许发车 */
    uint8_t auto_allowed;            /* 允许航向闭环自动转向 */
    uint8_t stop_request;            /* 请求正常停车，直至重新授权 */
    uint8_t arrived;                 /* 到达锁存 */
    uint8_t target_fresh;            /* 本次调用更新了目标方位角，供下发给航向闭环 */
    uint8_t solve_pending;
} sky_waypoint_t;

void sky_waypoint_init(sky_waypoint_t *wp, uint32_t now_us);
/* 显式重新授权：清除到达与失效锁存，保留目标，等待定位有效后允许发车。 */
void sky_waypoint_reset(sky_waypoint_t *wp);
/* 更新目标不解除停车锁存，重复下发同一目标无副作用。坐标越界返回 0，保留原目标。 */
uint8_t sky_waypoint_set_target(sky_waypoint_t *wp, int32_t lat_e7, int32_t lon_e7);
void sky_waypoint_clear_target(sky_waypoint_t *wp);
/* 每 1 ms 调用。仅在新定位或目标变化时解算距离和方位角，不等待外设。 */
void sky_waypoint_update(sky_waypoint_t *wp, const sky_wp_input_t *in, uint32_t now_us);

#endif
