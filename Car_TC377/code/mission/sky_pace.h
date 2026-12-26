#ifndef SKY_PACE_H
#define SKY_PACE_H

#include "code/mission/sky_route.h"

#define SKY_PACE_CRUISE_MM_S 2000
#define SKY_PACE_STEP_MM_S   15   /* 50 Hz，750 mm/s²，仅仿真初值 */

typedef enum {
    SKY_PACE_STOP, SKY_PACE_CRUISE, SKY_PACE_APPROACH,
    SKY_PACE_HOLD, SKY_PACE_RECOVER, SKY_PACE_CAUTION
} sky_pace_phase_t;

typedef struct {
    sky_motion_ref_t ref;         /* 只规划纵向地速，翼面、曲率保留零 */
    sky_pace_phase_t phase;
    int32_t goal_mm_s;            /* 限斜率前的目标 */
    int32_t lead_mm;              /* 调速触发时冻结，直至入区 */
    uint8_t element, late;        /* 已确认项目，距离不足标志 */
    uint8_t candidate, votes, entry_index, leg, count;
    uint8_t seen_obs;
    uint32_t obs_seq, capture_us;
} sky_pace_t;

/* 零初始化，每 20 ms 输入同一帧融合和路线，obs 可为空。赛程独立确认进出区。
 * 仅软件回放使用。无效输入立即给 STOP，不生成电机或舵机指令。 */
void sky_pace_update(sky_pace_t *p, const sky_course_t *c, const sky_route_t *r,
                     const sky_fused_state_t *f, const sky_vision_obs_t *obs, uint32_t now_us);

#endif
