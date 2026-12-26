#ifndef SKY_DISPATCH_H
#define SKY_DISPATCH_H

#include "code/mission/sky_course.h"

/* 独立的仿真意图，不定义实际舵角、空速或电机命令。 */
typedef enum {
    SKY_WING_NEUTRAL, SKY_WING_GROUND, SKY_WING_RUNUP, SKY_WING_LAUNCH, SKY_WING_GLIDE
} sky_wing_intent_t;

typedef struct {
    uint32_t t_us;
    uint8_t leg;                          /* 本方向证据，不跨掉头复用 */
    uint8_t prepare, aligned, wing_ready;
    uint32_t available_mm, required_mm;   /* 当前直线及所需助跑加中止余量 */
    uint8_t launch_window, launch_ok;     /* 起飞窗口、空速/姿态许可接口 */
    uint8_t airborne, cleared, contact, stable;
    uint8_t slow, turned, finish;         /* 减速点、绕桶完成、冲线 */
    int32_t ground_ref_mm_s;             /* 仅越野巡航时取 V0.19 输出 */
} sky_dispatch_input_t;

typedef struct {
    sky_wing_intent_t wing;
    int32_t target_mm_s;
    uint8_t drive, track;
} sky_dispatch_output_t;

typedef struct {
    sky_dispatch_output_t out;
    uint32_t since_us;
    sky_course_phase_t phase;
    uint8_t launched, launch_mask, clear_mask, stable_mask;
} sky_dispatch_t;

/* V0.14 持有唯一赛程进度。START 和越野进出区事件由场景提供。
 * 零初始化后每 5 ms 调用。返回 0 锁止，完成及锁止均清空输出。 */
uint8_t sky_dispatch_step(sky_dispatch_t *d, sky_course_t *c, const sky_dispatch_input_t *in,
                          uint32_t now_us);

#endif
