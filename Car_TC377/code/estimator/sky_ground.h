#ifndef SKY_GROUND_H
#define SKY_GROUND_H

#include "code/common/sky_contracts.h"
#include "code/estimator/sky_heading.h"

/* 离线回放初值。仅适用于已确认接地的前行工况。 */
#define SKY_GROUND_WHEEL_MS       50u
#define SKY_GROUND_GPS_MS        100u
#define SKY_GROUND_COAST_MS     2500u
#define SKY_GROUND_RESIDUAL_MM  3000u
#define SKY_GROUND_SPEED_MM_S  30000u
#define SKY_GROUND_FIELD_MM   500000u

typedef struct {
    uint32_t seq, t_us;
    int32_t speed_mm_s;    /* 已换算的车体前向速度，反向不参与 */
    uint8_t valid, slip;
} sky_wheel_obs_t;

/* 下向光流的预留输入。尺度校准、姿态补偿、质量门限验证前不参与推算。 */
typedef struct {
    uint32_t seq, t_us;
    int32_t forward_mm_s, right_mm_s;
    uint8_t valid, quality, scale_valid;
} sky_flow_obs_t;

typedef struct {
    const sky_gps_t *gps;          /* 可为空。同一定位序号至多校正一次 */
    const sky_heading_t *heading;  /* IMU 相对 Yaw 与 GPS 航迹对准后的真北航向 */
    const sky_wheel_obs_t *wheel;
    const sky_flow_obs_t *flow;    /* 可为空 */
    uint8_t grounded;              /* 1 确认接地，0 离地或未知 */
} sky_ground_input_t;

typedef enum {
    SKY_GROUND_OFF, SKY_GROUND_NO_CONTACT, SKY_GROUND_NO_HEADING, SKY_GROUND_NO_WHEEL,
    SKY_GROUND_WAIT_GPS, SKY_GROUND_FIX, SKY_GROUND_PREDICT, SKY_GROUND_LOST
} sky_ground_status_t;

typedef struct {
    sky_fused_state_t fused;       /* x 东、y 北，mm，heading_mrad 真北起顺时针 */
    sky_ground_status_t status;
    uint32_t corrections, rejected;
    uint32_t last_fix_us;          /* 最后采纳的 GPS 样本时间，预测不续期 */
    int32_t lat_e7, lon_e7;        /* 场地固定原点，不能在换向时重置 */
    float east_mm, north_mm;
    uint32_t gps_seq, gps_us, wheel_seq, wheel_us, yaw_ref, heading_seq;
    uint32_t blocked_us;
    int32_t wheel_mm_s;
    uint16_t heading_cdeg;
    uint8_t configured, gps_seen, wheel_seen, tracking, blocked;
} sky_ground_t;

/* Shared bounded residual correction. Inputs must pass the residual gate. */
static inline void sky_ground_nudge(float *east, float *north, float dx, float dy,
                                    float residual, float max_step)
{
    float gain=0.25f;
    if (residual*gain>max_step) { gain=max_step/residual; }
    *east+=gain*dx;
    *north+=gain*dy;
}

uint8_t sky_ground_init(sky_ground_t *g, int32_t lat_e7, int32_t lon_e7);
/* 每个新 IMU 航向样本调用一次，推荐 5 ms。只发布有效位置或显式无效快照。 */
sky_ground_status_t sky_ground_update(sky_ground_t *g, const sky_ground_input_t *in, uint32_t now_us);

#endif
