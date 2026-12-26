#ifndef SKY_TRACK_H
#define SKY_TRACK_H

#include "code/mission/sky_route.h"

/* V0.17 仿真初值。位置参考点为后轴中心，输出为单轨模型等效前轮角。 */
#define SKY_TRACK_WHEELBASE_MM     215
#define SKY_TRACK_MIN_LOOK_MM      600u
#define SKY_TRACK_MAX_LOOK_MM     2000u
#define SKY_TRACK_LIMIT_MRAD       450
#define SKY_TRACK_STEP_MRAD         30   /* 10 ms 最大变化量 */
#define SKY_TRACK_END_MM           100u

typedef enum {
    SKY_TRACK_OFF, SKY_TRACK_OK, SKY_TRACK_BAD_STATE, SKY_TRACK_STALE,
    SKY_TRACK_BAD_ROUTE, SKY_TRACK_INACTIVE, SKY_TRACK_BEHIND, SKY_TRACK_END
} sky_track_status_t;

typedef struct {
    sky_track_status_t status;
    uint8_t valid;
    uint8_t segment;             /* 前视点所在段 */
    uint32_t seq, t_us;          /* 消费的融合快照 */
    uint32_t look_mm;            /* 实际前视沿程，末端截短 */
    int32_t target_x_mm, target_y_mm;
    int32_t desired_mrad;        /* 幅值限制后，变化率限制前 */
    int32_t steer_mrad;          /* 右正左负，非舵机脉宽 */
} sky_track_t;

/* 零初始化。对应同一份快照先调用 sky_route_update，再在 10 ms 节拍调用本函数。
 * 仅作地面前行模拟，失效立即撤销角度请求。重复同一有效快照不叠加转角。 */
sky_track_status_t sky_track_update(sky_track_t *ctrl, const sky_route_t *route,
                                    const sky_course_t *course, const sky_fused_state_t *pos,
                                    uint32_t now_us);

#endif
