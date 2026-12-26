#ifndef SKY_ROUTE_H
#define SKY_ROUTE_H

#include "code/mission/sky_course.h"

/* V0.15 回放初值，未做场地标定。每个方向独立装载。 */
#define SKY_ROUTE_MAX_POINTS  32u
#define SKY_ROUTE_LIMIT_MM    500000
#define SKY_ROUTE_WIDTH_MM    1500u  /* 到有限线段的最大偏离 */
#define SKY_ROUTE_STEP_MM     5000u  /* 单次回放采样允许的沿程变化 */

typedef enum { SKY_R_VIA, SKY_R_ENTRY, SKY_R_FLIGHT } sky_route_mark_t;
typedef struct {
    int32_t x_mm;  /* 东，同一场地原点 */
    int32_t y_mm;  /* 北 */
    sky_route_mark_t mark;
} sky_route_point_t;

typedef enum {
    SKY_R_OK, SKY_R_BAD_MAP, SKY_R_WRONG_LEG, SKY_R_NO_POS, SKY_R_STALE,
    SKY_R_DUPLICATE, SKY_R_OFF_PATH, SKY_R_JUMP, SKY_R_INACTIVE
} sky_route_result_t;

typedef struct {
    sky_route_result_t result;
    uint8_t valid;         /* 本帧投影可用 */
    uint8_t segment;       /* 线段起点下标，从 0 开始 */
    uint8_t has_entry;     /* 有待确认的入口，包括飞跃区 */
    uint8_t entry_index;   /* 入口航点下标，仅 has_entry=1 时有效 */
    uint32_t along_mm;     /* 从本方向起点累计的折线里程 */
    int32_t lateral_mm;    /* 面向行进方向，右正左负 */
    int32_t remaining_mm;  /* 沿程到入口，负数表示已越线但赛程尚未确认 */
} sky_route_fix_t;

typedef struct {
    const sky_route_point_t *points;  /* 调用方保证表在使用期间只读且有效 */
    uint32_t distance_mm[SKY_ROUTE_MAX_POINTS];
    uint8_t marks[3];
    uint8_t count;
    uint8_t leg;
    uint8_t segment;
    uint32_t along_mm;
    uint8_t seen;
    uint32_t last_seq;
    uint32_t last_us;
    sky_route_fix_t fix;
} sky_route_t;

/* 首点必须为 VIA。去程 ENTRY、ENTRY、FLIGHT，返程 FLIGHT、ENTRY、ENTRY，
 * 中间可插入 VIA。初始化失败返回 0 并清除旧进度。 */
uint8_t sky_route_init(sky_route_t *r, const sky_route_point_t *points, uint8_t count, uint8_t leg);
/* 项目内部短路线全部为 VIA，不伪造全场入口或飞跃标记。 */
uint8_t sky_route_init_local(sky_route_t *r, const sky_route_point_t *points, uint8_t count, uint8_t leg);
/* 每份新融合快照调用一次。只读赛程，不凭到达航点生成事件。拒收时 fix 清空并给出原因。 */
sky_route_result_t sky_route_update(sky_route_t *r, const sky_course_t *course,
                                    const sky_fused_state_t *pos, uint32_t now_us);

#endif
