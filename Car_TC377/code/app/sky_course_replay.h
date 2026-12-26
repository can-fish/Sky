#ifndef SKY_COURSE_REPLAY_H
#define SKY_COURSE_REPLAY_H

#include "code/mission/sky_route.h"

/* 0 保留 V0.13 台架。1 赛程与路线，2 地面融合，3 路径跟踪，4 锥桶穿隙，
 * 5 越野调速，6 全赛程，7 机翼舵机与全赛程联合回放。 */
#ifndef SKY_COURSE_REPLAY
#define SKY_COURSE_REPLAY 0
#endif
#if SKY_COURSE_REPLAY < 0 || SKY_COURSE_REPLAY > 7
#error "Invalid course replay selection"
#endif

typedef struct {
    sky_course_t course;
    sky_route_t route;
    sky_course_event_t event;  /* 最近一次输入，供 ADS 观察 */
    uint32_t base_us;
    uint32_t index;            /* 位置帧数，包含无事件的帧 */
    uint32_t events;
    uint8_t done;
    uint8_t failed;
    uint8_t uart_ready;
    uint16_t remaining;
    const char *pending;
    char line[128];
    uint32_t summary_us;
    uint32_t dropped;
} sky_course_replay_t;

void sky_course_replay_init(sky_course_replay_t *r, uint32_t now_us);
void sky_course_replay_poll(sky_course_replay_t *r, uint32_t now_us);

#endif
