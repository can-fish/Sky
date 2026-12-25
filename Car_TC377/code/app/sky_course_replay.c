#include "code/app/sky_course_replay.h"
#include "code/app/sky_replay_line.h"
#include "code/bsp/sky_uart.h"
#include "code/services/sky_periodic.h"
#include <string.h>

/* 模拟场地坐标，单位 mm。两张表在同一场地系下，返程沿部分原路反向通过。
 * 入口只标槽位，具体越野项目由独立的 ENTER 标注决定。 */
static const sky_route_point_t outbound[] = {
    { 0, 0, SKY_R_VIA }, { 0, 4000, SKY_R_VIA }, { 10000, 4000, SKY_R_ENTRY },
    { 19000, 4000, SKY_R_ENTRY }, { 49000, 4000, SKY_R_FLIGHT }, { 80000, 4000, SKY_R_VIA }
};
static const sky_route_point_t inbound[] = {
    { 80000, 4000, SKY_R_VIA }, { 57000, 4000, SKY_R_FLIGHT },
    { 36000, 4000, SKY_R_ENTRY }, { 20000, 4000, SKY_R_ENTRY }, { 0, 4000, SKY_R_VIA }
};

typedef struct {
    int32_t x_mm, y_mm;
    uint8_t annotated;
    sky_course_event_t event;
} replay_frame_t;

/* 播放间隔只控制回放速度。无标注的帧只更新位置，距离为零也不会合成事件。
 * RUNUP 的可用直线为独立量测样例，不能直接用折线路程代替。 */
#define SAMPLE(x, y) { .x_mm = (x), .y_mm = (y) }
#define EVENT(x, y, ...) { (x), (y), 1u, { __VA_ARGS__ } }
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))
static const replay_frame_t demo[] = {
    EVENT(0, 0, .kind = SKY_E_START),
    SAMPLE(100, 3000), SAMPLE(2000, 4000), SAMPLE(6000, 4000), SAMPLE(10000, 4000),
    EVENT(10000, 4000, .kind = SKY_E_ENTER, .element = SKY_ELEMENT_GRASS),
    EVENT(14000, 4000, .kind = SKY_E_EXIT, .element = SKY_ELEMENT_GRASS),
    SAMPLE(19000, 4000),
    EVENT(19000, 4000, .kind = SKY_E_ENTER, .element = SKY_ELEMENT_CONES, .gaps = 3u),
    EVENT(20000, 4400, .kind = SKY_E_GAP, .element = SKY_ELEMENT_CONES, .gap = 1u, .side = -1),
    EVENT(21000, 3600, .kind = SKY_E_GAP, .element = SKY_ELEMENT_CONES, .gap = 2u, .side = 1),
    EVENT(22000, 4400, .kind = SKY_E_GAP, .element = SKY_ELEMENT_CONES, .gap = 3u, .side = -1),
    EVENT(23000, 4000, .kind = SKY_E_EXIT, .element = SKY_ELEMENT_CONES),
    EVENT(23500, 4000, .kind = SKY_E_PREPARE),
    EVENT(24000, 4000, .kind = SKY_E_RUNUP, .available_mm = 25000u, .required_mm = 20000u),
    SAMPLE(29000, 4000), SAMPLE(34000, 4000), SAMPLE(39000, 4000), SAMPLE(44000, 4000),
    SAMPLE(49000, 4000),
    EVENT(49000, 4000, .kind = SKY_E_LIFTOFF),
    SAMPLE(53000, 4000),
    EVENT(57000, 4000, .kind = SKY_E_CLEAR),
    EVENT(59000, 4000, .kind = SKY_E_TOUCH),
    EVENT(60000, 4000, .kind = SKY_E_BOUNCE),
    EVENT(61000, 4000, .kind = SKY_E_TOUCH),
    EVENT(62000, 4000, .kind = SKY_E_STABLE),
    SAMPLE(67000, 4000), SAMPLE(72000, 4000),
    EVENT(77000, 4000, .kind = SKY_E_SLOW),
    EVENT(80000, 4000, .kind = SKY_E_TURN),
    EVENT(80000, 4000, .kind = SKY_E_ALIGN, .leg = 1u),
    EVENT(80000, 4000, .kind = SKY_E_RUNUP, .leg = 1u, .available_mm = 23000u, .required_mm = 21000u),
    SAMPLE(75000, 4000), SAMPLE(70000, 4000), SAMPLE(65000, 4000), SAMPLE(61000, 4000),
    SAMPLE(57000, 4000),
    EVENT(57000, 4000, .kind = SKY_E_LIFTOFF, .leg = 1u),
    SAMPLE(53000, 4000),
    EVENT(49000, 4000, .kind = SKY_E_CLEAR, .leg = 1u),
    EVENT(47000, 4000, .kind = SKY_E_TOUCH, .leg = 1u),
    EVENT(46000, 4000, .kind = SKY_E_STABLE, .leg = 1u),
    SAMPLE(41000, 4000), SAMPLE(36000, 4000),
    EVENT(36000, 4000, .kind = SKY_E_ENTER, .leg = 1u, .element = SKY_ELEMENT_BUMP),
    EVENT(32000, 4000, .kind = SKY_E_EXIT, .leg = 1u, .element = SKY_ELEMENT_BUMP),
    SAMPLE(28000, 4000), SAMPLE(24000, 4000), SAMPLE(20000, 4000),
    EVENT(20000, 4000, .kind = SKY_E_ENTER, .leg = 1u, .element = SKY_ELEMENT_RAMP),
    EVENT(16000, 4000, .kind = SKY_E_EXIT, .leg = 1u, .element = SKY_ELEMENT_RAMP),
    SAMPLE(12000, 4000), SAMPLE(8000, 4000), SAMPLE(4000, 4000), SAMPLE(0, 4000),
    EVENT(0, 4000, .kind = SKY_E_FINISH, .leg = 1u)
};

void sky_course_replay_init(sky_course_replay_t *r, uint32_t now_us)
{
    *r = (sky_course_replay_t){ .base_us = now_us };
    sky_course_reset(&r->course);
    r->uart_ready = sky_uart_init();
    if (!sky_route_init(&r->route, outbound, COUNT(outbound), 0u)) {
        r->failed = r->done = 1u;
    }
}

static uint8_t next_frame(sky_course_replay_t *r, uint32_t now_us)
{
    const replay_frame_t *frame = &demo[r->index++];
    sky_fused_state_t pos = { .seq = r->index, .t_us = now_us, .valid_mask = SKY_VALID_POS,
                              .x_mm = frame->x_mm, .y_mm = frame->y_mm };
    if (frame->annotated) {
        r->event = frame->event;
        r->event.seq = ++r->events;
        r->event.t_us = now_us;
        r->event.confirmed = 1u;
        if (sky_course_apply(&r->course, &r->event, now_us) != SKY_C_OK) { return 0u; }
    }
    if (r->course.leg != r->route.leg && !sky_route_init(&r->route, inbound, COUNT(inbound), 1u)) {
        return 0u;
    }
    sky_route_result_t result = sky_route_update(&r->route, &r->course, &pos, now_us);
    if (r->index == COUNT(demo)) {
        r->done = 1u;
        return result == SKY_R_INACTIVE && r->course.phase == SKY_C_FINISHED &&
               r->course.flight_mask == 3u && r->course.count == 4u && !r->course.bypass_mask;
    }
    return result == SKY_R_OK;
}

static const char *event_line(const sky_course_event_t *e)
{
    static const char *const names[] = {
        "COURSE V0.15 REPLAY START\r\n", "ENTER\r\n", "GAP\r\n", "EXIT\r\n",
        "PREPARE\r\n", "RUNUP\r\n", "LIFTOFF\r\n", "CLEAR\r\n", "TOUCH\r\n",
        "BOUNCE\r\n", "STABLE\r\n", "BYPASS\r\n", "SLOW\r\n", "TURN\r\n",
        "ALIGN\r\n", "FINISH\r\n", "STOP\r\n"
    };
    static const char *const entries[] = {
        "UNKNOWN\r\n", "ENTER RAMP\r\n", "ENTER BUMP\r\n", "ENTER GRASS\r\n", "ENTER CONES\r\n"
    };
    if (e->kind == SKY_E_ENTER) { return entries[e->element]; }
    if (e->kind == SKY_E_GAP) { return e->side < 0 ? "GAP LEFT\r\n" : "GAP RIGHT\r\n"; }
    return names[e->kind];
}

/* 只在上一行已发送完毕时复用 line。字段固定，避免引入浮点格式化或阻塞式串口。 */
static void field(sky_course_replay_t *r, const char *name, int32_t value)
{
    sky_replay_field(r->line, sizeof(r->line), &r->remaining, name, value);
}

static void route_line(sky_course_replay_t *r)
{
    const sky_route_fix_t *f = &r->route.fix;
    field(r, "ROUTE leg=", r->route.leg);
    field(r, " seg=", f->segment);
    field(r, " s_mm=", (int32_t)f->along_mm);
    field(r, " lat_mm=", f->lateral_mm);
    if (f->has_entry) {
        field(r, " entry=", f->entry_index);
        field(r, " left_mm=", f->remaining_mm);
    }
    r->line[r->remaining++] = '\r';
    r->line[r->remaining++] = '\n';
    r->pending = r->line;
}

void sky_course_replay_poll(sky_course_replay_t *r, uint32_t now_us)
{
    uint8_t report = 0u;
    if (!r->done && sky_periodic_take(&r->base_us, now_us, 20000u)) {
        if (!next_frame(r, now_us)) { r->failed = r->done = 1u; }
        r->summary_us = now_us;
        report = 1u;
    } else if (r->done && sky_periodic_take(&r->summary_us, now_us, 1000000u)) {
        report = 1u;
    }
    if (!r->uart_ready) { return; }
    if (report) {
        if (r->remaining) { ++r->dropped; }
        else if (!r->done && !demo[r->index - 1u].annotated) { route_line(r); }
        else {
            r->pending = r->failed ? "COURSE V0.15 REPLAY FAIL\r\n" :
                         r->done ? "COURSE V0.15 REPLAY FINISH elements=4 flights=2\r\n" :
                         event_line(&r->event);
            r->remaining = (uint16_t)strlen(r->pending);
        }
    }
    if (r->remaining) {
        uint16_t sent = sky_uart_try_write(r->pending, r->remaining);
        r->pending += sent;
        r->remaining -= sent;
    }
}
