#ifndef SKY_BLDC_H
#define SKY_BLDC_H

#include "code/safety/sky_gate.h"

/* 仅供架空台架。DISABLED 表示输出初始化失败，不能由 S2 重试。 */
typedef enum {
    SKY_BLDC_DISABLED = 0,
    SKY_BLDC_IDLE,
    SKY_BLDC_RAMP,
    SKY_BLDC_HOLD,
    SKY_BLDC_STOPPING
} sky_bldc_state_t;

typedef struct {
    sky_bldc_state_t state;
    uint32_t entered_us;
    uint16_t duty_pm;
    uint8_t phase;
} sky_bldc_t;

void sky_bldc_init(sky_bldc_t *motor);
void sky_bldc_step(sky_bldc_t *motor, uint32_t now_us, const sky_gate_t *gate);

#endif
