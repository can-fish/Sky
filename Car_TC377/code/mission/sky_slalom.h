#ifndef SKY_SLALOM_H
#define SKY_SLALOM_H

#include "code/mission/sky_route.h"

#define SKY_SLALOM_MAX 6u

typedef struct { int32_t x, y; } sky_xy_t; /* 东、北，mm */
typedef struct {
    int32_t front, rear, half_width;             /* 后轴前后悬伸及半宽 */
    int32_t wing_front, wing_rear, half_span;    /* 翼面包络 [-wing_rear, wing_front] */
    int32_t radius, margin;                      /* 锥桶底半径、额外净空 */
} sky_envelope_t;

typedef struct {
    sky_xy_t entry, exit;
    sky_xy_t cones[SKY_SLALOM_MAX];             /* 按行驶次序，不含掉头桶 */
    uint8_t count;
    sky_envelope_t shape;
    int32_t offset_mm;                         /* 绕每个桶的侧向偏移 */
} sky_slalom_map_t;

typedef struct {
    sky_route_point_t points[SKY_ROUTE_MAX_POINTS];
    uint8_t count;
    int8_t first_side;                         /* 首桶从哪侧绕过，-1 左，+1 右 */
} sky_slalom_plan_t;

typedef struct { float x, y, yaw; } sky_pose_t; /* 后轴中心 mm，真北顺时针 rad */
typedef struct {
    float body, wing, left_tip, right_tip;      /* 分别对所有桶求最小值，已扣桶半径 */
} sky_clearance_t;

typedef enum {
    SKY_SLALOM_OK, SKY_SLALOM_BAD_MAP, SKY_SLALOM_TOO_TIGHT,
    SKY_SLALOM_UNSAFE, SKY_SLALOM_MISSED, SKY_SLALOM_WRONG_WAY
} sky_slalom_result_t;

typedef struct {
    sky_pose_t previous;
    sky_clearance_t current, minimum;
    sky_slalom_result_t result;                /* 首次异常锁存 */
    uint8_t seen, passed;
    int8_t side[SKY_SLALOM_MAX - 1u];           /* 各连线上一次非零侧别，触线不算穿过 */
    int8_t last_side;                          /* 刚穿过间隙的方向，首隙为 -first_side */
} sky_slalom_check_t;

/* 3–6 桶，输入表在规划及检查期间保持不变。失败时 plan.count=0。 */
sky_slalom_result_t sky_slalom_plan(sky_slalom_plan_t *plan, const sky_slalom_map_t *map);
sky_clearance_t sky_slalom_clearance(const sky_slalom_map_t *map, sky_pose_t pose);
/* 零初始化。每个模型步传入一次真值。逐个检查有限间隙和车翼扫过的净空。 */
sky_slalom_result_t sky_slalom_check(sky_slalom_check_t *check, const sky_slalom_map_t *map,
                                     const sky_slalom_plan_t *plan, sky_pose_t pose);

#endif
