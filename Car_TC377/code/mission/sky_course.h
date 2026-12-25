#ifndef SKY_COURSE_H
#define SKY_COURSE_H

#include "code/common/sky_contracts.h"

/* V0.14 赛程进度。输入为人工标注或上游已确认的事件，不生成执行指令。 */
typedef enum {
    SKY_C_OFF, SKY_C_CRUISE, SKY_C_ELEMENT, SKY_C_APPROACH, SKY_C_RUNUP,
    SKY_C_GLIDE, SKY_C_OVER, SKY_C_TOUCHDOWN, SKY_C_RECOVER, SKY_C_TURN,
    SKY_C_ALIGN, SKY_C_FINISHED, SKY_C_STOPPED
} sky_course_phase_t;

typedef enum {
    SKY_E_START, SKY_E_ENTER, SKY_E_GAP, SKY_E_EXIT, SKY_E_PREPARE,
    SKY_E_RUNUP, SKY_E_LIFTOFF, SKY_E_CLEAR, SKY_E_TOUCH, SKY_E_BOUNCE,
    SKY_E_STABLE, SKY_E_BYPASS, SKY_E_SLOW, SKY_E_TURN, SKY_E_ALIGN,
    SKY_E_FINISH, SKY_E_STOP
} sky_course_kind_t;

typedef enum {
    SKY_C_OK, SKY_C_INVALID, SKY_C_STALE, SKY_C_DUPLICATE, SKY_C_WRONG_LEG,
    SKY_C_ORDER, SKY_C_REPEAT, SKY_C_GAP_ERROR, SKY_C_SHORT, SKY_C_EARLY_TOUCH
} sky_course_result_t;

typedef struct {
    uint32_t seq;                /* 单一标注事件流，允许 u32 回绕 */
    uint32_t t_us;               /* 事件发生时刻 */
    sky_course_kind_t kind;
    uint8_t confirmed;           /* 1 表示有该事件的完整证据 */
    uint8_t leg;                 /* 0 去程，1 返程。TURN 属去程，ALIGN 属返程 */
    uint8_t element;             /* ENTER、GAP、EXIT 使用 SKY_ELEMENT_* */
    uint8_t gaps;                /* 锥桶 ENTER 指明间隙总数 */
    uint8_t gap;                 /* GAP 从 1 开始 */
    int8_t side;                 /* GAP 穿越方向，-1 左，+1 右 */
    uint32_t available_mm;       /* RUNUP 当前方向实测可用直线 */
    uint32_t required_mm;        /* RUNUP 对应构型所需总长，含中止余量 */
} sky_course_event_t;

typedef struct {
    sky_course_phase_t phase;
    sky_course_result_t result;
    uint32_t last_seq;
    uint32_t last_us;
    uint8_t seen;
    uint8_t has_time;
    uint8_t leg;
    uint8_t completed_mask;      /* 第 element-1 位，四项全过为 0x0f */
    uint8_t count;
    uint8_t element;
    uint8_t gaps;
    uint8_t passed;
    int8_t last_side;
    uint8_t flight_mask;         /* bit0 去程，bit1 返程，下同 */
    uint8_t bypass_mask;
} sky_course_t;

void sky_course_reset(sky_course_t *course);
/* 每次调用处理一条标注。拒绝的有效序号也会消费，不能在新阶段重放。 */
sky_course_result_t sky_course_apply(sky_course_t *course, const sky_course_event_t *event,
                                    uint32_t now_us);

#endif
