#include "code/control/sky_wing.h"
#include "code/common/sky_stamp.h"
#include <string.h>

/* 仅用于软件时序试验。安装角相对于机械基准，不等于气动迎角。 */
const sky_wing_config_t sky_wing_demo = {
    .wing_mdeg = {-12000, 0, 16000}, .servo_mdeg = {-15000, 0, 20000},
    .target_mdeg = {0, -4000, 0, 8000, 4000},
    .rate_mdeg_s = 100000, .tolerance_mdeg = 200, .settle_ms = 25u, .timeout_ms = 500u
};

static int between(int32_t x, int32_t a, int32_t b)
{
    return a < b ? x >= a && x <= b : x >= b && x <= a;
}

static int valid_config(const sky_wing_config_t *c)
{
    if (!c || c->rate_mdeg_s < 2000 || c->rate_mdeg_s > 1000000 ||
        c->tolerance_mdeg <= 0 || c->tolerance_mdeg > 2000 ||
        c->settle_ms < 5u || c->timeout_ms <= c->settle_ms || c->timeout_ms > 60000u) { return 0; }
    const int32_t *a = c->wing_mdeg, *s = c->servo_mdeg;
    if (!(a[0] < a[1] && a[1] < a[2]) ||
        !((s[0] < s[1] && s[1] < s[2]) || (s[0] > s[1] && s[1] > s[2]))) { return 0; }
    for (unsigned j = 0; j < 3u; ++j) {
        if (!between(a[j], -180000, 180000) || !between(s[j], -360000, 360000)) { return 0; }
    }
    for (unsigned j = 0; j <= SKY_WING_GLIDE; ++j) {
        if (!between(c->target_mdeg[j], a[0], a[2])) { return 0; }
    }
    return 1;
}

/* 正反映射共用一张分段线性表。调用前已经校验区间和单调性。 */
static int32_t convert(int32_t x, const int32_t from[3], const int32_t to[3])
{
    unsigned j = between(x, from[0], from[1]) ? 0u : 1u;
    int64_t num = (int64_t)(x - from[j]) * (to[j + 1u] - to[j]);
    int32_t den = from[j + 1u] - from[j];
    if (den < 0) { num = -num; den = -den; }
    return to[j] + (int32_t)((num + (num < 0 ? -den / 2 : den / 2)) / den);
}

static uint8_t fault(sky_wing_t *w, sky_wing_fault_t reason)
{
    w->fault = reason;
    w->ready = w->enabled = w->settling = 0u;
    w->step_mdeg = 0;
    return 0u; /* 冻结最后一条轴角，故障不自动驱动回中 */
}

uint8_t sky_wing_init(sky_wing_t *w, const sky_wing_config_t *config)
{
    if (!valid_config(config)) {
        memset(w, 0, sizeof(*w));
        return fault(w, SKY_WING_BAD_CONFIG);
    }
    sky_wing_config_t copy = *config;
    memset(w, 0, sizeof(*w));
    w->config = copy;
    w->initialized = 1u;
    return 1u;
}

/* 求出按每拍减速 a 能停在剩余行程内的最大步长。再限制本拍加减速，
 * 中途反向也要先减速。最多用 10 拍从静止升到轴速上限。 */
static int32_t slew(int32_t delta, int32_t previous, int32_t limit)
{
    int32_t a = (limit + 9) / 10;
    int32_t distance = delta < 0 ? -delta : delta;
    int32_t lo = 0, hi = limit;
    while (lo < hi) {
        int32_t v = (lo + hi + 1) / 2;
        int32_t n = (v + a - 1) / a;
        if (n * v - a * n * (n - 1) / 2 <= distance) { lo = v; }
        else { hi = v - 1; }
    }
    int32_t step = delta < 0 ? -lo : lo;
    if (step > previous + a) { return previous + a; }
    if (step < previous - a) { return previous - a; }
    return step;
}

uint8_t sky_wing_step(sky_wing_t *w, sky_wing_intent_t intent,
                      const sky_wing_feedback_t *f, uint32_t now)
{
    if (w->fault != SKY_WING_OK) { return 0u; }
    if (!w->initialized) { return fault(w, SKY_WING_BAD_CONFIG); }
    if ((unsigned)intent > SKY_WING_GLIDE) { return fault(w, SKY_WING_BAD_INTENT); }
    uint32_t dt = sky_age_us(now, w->last_us);
    if (w->seen && (dt < SKY_WING_PERIOD_US || dt > SKY_AGE_CONTROL_MS * 1000u)) {
        return fault(w, SKY_WING_TIMING);
    }
    if (!f || f->valid != 1u) { return fault(w, SKY_WING_BAD_FEEDBACK); }
    if (!sky_fresh_ms(now, f->t_us, SKY_AGE_CONTROL_MS)) { return fault(w, SKY_WING_STALE); }
    const sky_wing_config_t *c = &w->config;
    if (!between(f->servo_mdeg, c->servo_mdeg[0], c->servo_mdeg[2])) {
        return fault(w, SKY_WING_LIMIT);
    }
    uint8_t fresh = !w->seen || f->seq != w->seq;
    if (w->seen && (f->seq - w->seq >= 0x80000000u ||
        (fresh && (!sky_age_us(f->t_us, w->feedback_us) || sky_age_us(f->t_us, w->feedback_us) >= 0x80000000u)) ||
        (!fresh && (f->t_us != w->feedback_us || f->servo_mdeg != w->last_servo_mdeg)))) {
        return fault(w, SKY_WING_BAD_FEEDBACK);
    }
    if (!w->seen || intent != w->intent) {
        w->since_us = now;
        w->settling = w->ready = 0u;
        w->intent = intent;
    }
    if (!w->ready && sky_age_us(now, w->since_us) > c->timeout_ms * 1000u) {
        return fault(w, SKY_WING_TIMEOUT);
    }
    w->goal_mdeg = c->target_mdeg[intent];
    int32_t target = convert(w->goal_mdeg, c->wing_mdeg, c->servo_mdeg);
    if (!w->seen) { w->servo_cmd_mdeg = f->servo_mdeg; }
    else {
        w->step_mdeg = slew(target - w->servo_cmd_mdeg, w->step_mdeg, c->rate_mdeg_s / 200);
        w->servo_cmd_mdeg += w->step_mdeg;
    }
    if (!between(w->servo_cmd_mdeg, c->servo_mdeg[0], c->servo_mdeg[2])) {
        return fault(w, SKY_WING_LIMIT);
    }
    w->cmd_mdeg = convert(w->servo_cmd_mdeg, c->servo_mdeg, c->wing_mdeg);
    w->actual_mdeg = convert(f->servo_mdeg, c->servo_mdeg, c->wing_mdeg);
    int32_t error = w->actual_mdeg - w->goal_mdeg;
    if (w->servo_cmd_mdeg != target || w->step_mdeg || error > c->tolerance_mdeg ||
        error < -c->tolerance_mdeg) {
        if (w->ready) { w->since_us = now; }
        w->settling = w->ready = 0u;
    } else if (fresh) {
        if (!w->settling || sky_age_us(f->t_us, w->feedback_us) > SKY_WING_PERIOD_US) {
            if (w->ready) { w->since_us = now; }
            w->settled_us = f->t_us;
            w->settling = 1u;
        }
        w->ready = sky_age_us(f->t_us, w->settled_us) >= c->settle_ms * 1000u;
    }
    w->seq = f->seq;
    w->last_us = now;
    w->feedback_us = f->t_us;
    w->last_servo_mdeg = f->servo_mdeg;
    w->seen = w->enabled = 1u;
    return 1u;
}
