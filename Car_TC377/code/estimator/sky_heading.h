#ifndef SKY_HEADING_H
#define SKY_HEADING_H

#include "code/estimator/sky_attitude.h"
#include "code/estimator/sky_gps.h"

typedef enum {
    SKY_HEADING_OFF = 0, SKY_HEADING_WAIT, SKY_HEADING_ALIGN, SKY_HEADING_FUSED, SKY_HEADING_COAST
} sky_heading_state_t;

typedef struct {
    sky_heading_state_t state;
    uint8_t valid;
    uint16_t heading_cdeg;    /* 真北 0，顺时针 [0, 36000)，仅 valid 时可用 */
    uint32_t seq;             /* 对应的姿态样本 */
    uint32_t t_sample_us;
    uint32_t yaw_ref;
    uint32_t last_course_us;  /* 用于对准或修正的 GPS 原始接收时间 */
    uint32_t updates;         /* 本次 yaw_ref 内建立基准和后续修正次数 */
    float offset_cdeg;        /* 相对 Yaw 到真北航向的偏移，ALIGN 时为候选值 */
    int16_t last_yaw_cdeg;
    int16_t epoch_yaw_cdeg;   /* 同一 UTC 的第一条定位到达时的相对航向 */
    uint32_t gps_seq;
    uint32_t blocked_us;
    uint8_t blocked;
    uint8_t pending;
} sky_heading_t;

/* 零初始化，每 1 ms 在姿态及 GPS 更新后调用。allow_course 由应用层判断行驶方向和标定状态。 */
void sky_heading_update(sky_heading_t *h, const sky_attitude_t *att, const sky_gps_t *gps,
                        uint32_t now_us, uint8_t allow_course);

#endif
