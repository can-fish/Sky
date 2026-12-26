#ifndef SKY_WING_H
#define SKY_WING_H

#include "code/mission/sky_dispatch.h"

#define SKY_WING_PERIOD_US 5000u

/* 角度单位为毫度。三个实测安装角按递增填写，舵机轴角允许反向装配。 */
typedef struct {
    int32_t wing_mdeg[3], servo_mdeg[3];
    int32_t target_mdeg[5];  /* SKY_WING_NEUTRAL 至 SKY_WING_GLIDE */
    int32_t rate_mdeg_s, tolerance_mdeg;
    uint32_t settle_ms, timeout_ms;
} sky_wing_config_t;

typedef struct {
    uint32_t seq, t_us;
    int32_t servo_mdeg;
    uint8_t valid;
} sky_wing_feedback_t;

typedef enum {
    SKY_WING_OK, SKY_WING_BAD_CONFIG, SKY_WING_BAD_INTENT, SKY_WING_BAD_FEEDBACK,
    SKY_WING_STALE, SKY_WING_LIMIT, SKY_WING_TIMEOUT, SKY_WING_TIMING
} sky_wing_fault_t;

typedef struct {
    sky_wing_config_t config;
    sky_wing_intent_t intent;
    sky_wing_fault_t fault;
    int32_t goal_mdeg, cmd_mdeg, actual_mdeg;   /* 翼面 */
    int32_t servo_cmd_mdeg, step_mdeg;         /* 轴角指令及单周期增量 */
    int32_t last_servo_mdeg;
    uint32_t last_us, since_us, settled_us, seq, feedback_us;
    uint8_t initialized, seen, settling, ready, enabled;
} sky_wing_t;

extern const sky_wing_config_t sky_wing_demo;
/* 停止回放后重新初始化才生效，内部拷贝配置，首帧从实测轴角起步。 */
uint8_t sky_wing_init(sky_wing_t *w, const sky_wing_config_t *config);
uint8_t sky_wing_step(sky_wing_t *w, sky_wing_intent_t intent,
                      const sky_wing_feedback_t *feedback, uint32_t now_us);

#endif
