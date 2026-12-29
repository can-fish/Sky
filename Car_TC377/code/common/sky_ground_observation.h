#ifndef SKY_GROUND_OBSERVATION_H
#define SKY_GROUND_OBSERVATION_H

#include <stdint.h>

/* CPU1 每个标定后的相机帧发布一次。车体坐标以车辆后轴中心为原点，
 * 前为正 X，右为正 Y。边界和净宽使用地面投影，单位 mm。 */
typedef enum {
    SKY_VIEW_PATH, SKY_VIEW_APPROACH, SKY_VIEW_TERRAIN, SKY_VIEW_CONES,
    SKY_VIEW_EXIT, SKY_VIEW_BYPASS, SKY_VIEW_BYPASS_EXIT,
    SKY_VIEW_BARREL, SKY_VIEW_RETURN_PATH, SKY_VIEW_FINISH
} sky_ground_view_t;

typedef struct {
    uint32_t seq;
    uint32_t t_capture_us;
    uint8_t valid;
    uint8_t quality;
    uint8_t view;
    uint8_t gap_count;       /* 锥桶区的间隙总数，识别完整后给出 */
    uint8_t gap_target;      /* 当前可跟踪间隙，1 开始；0 使用通路前视点 */
    uint8_t gap_passed;      /* 视觉确认后轴已穿过的最近有限间隙，维持到下一间隙 */
    int8_t gap_side;         /* 最近穿越方向，左 -1，右 +1；锥桶区内与非零 gap_passed 一同保持 */
    uint16_t entry_mm;       /* APPROACH 时到入口的前向距离 */
    int16_t path_x_mm;       /* 无可行通路时填 0，不能用旧值代替 */
    int16_t path_y_mm;
    int16_t gap_x_mm;
    int16_t gap_y_mm;
    uint8_t project_kind, project_evidence; /* Optional typed project evidence, zero = unspecified evidence. */
    uint16_t gap_width_mm;   /* 当前间隙扣除桶底后的可用净宽 */
} sky_ground_observation_t;

/* 单生产者入口。不得发布模拟数据、重复时间戳或单凭计时推断的通过事件。 */
void sky_ground_observation_publish(const sky_ground_observation_t *obs);

#endif
