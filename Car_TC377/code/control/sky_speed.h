#ifndef SKY_SPEED_H
#define SKY_SPEED_H

#include "code/control/sky_speed_config.h"
#include "code/control/sky_speed_pi.h"

typedef enum {
    SKY_SPEED_OFF = 0,
    SKY_SPEED_START,
    SKY_SPEED_PI
} sky_speed_mode_t;

typedef struct {
    sky_speed_pi_t pi;
    sky_speed_mode_t mode;
    uint32_t started_us;
    uint16_t timed_start_pm, timed_max_pm, timed_timeout_ms; /* Zero outside timed runs. */
    uint16_t timed_duration_ms;
    uint16_t decel_steps, decel_pm; /* Frozen on entry to the timed slowdown. */
    uint16_t target_rpm;   /* 用户设定，跨正常停车保留 */
    uint16_t ref_rpm;      /* 本周期已缓升的参考 */
    uint16_t request_pm;   /* 交给安全仲裁的占空比请求 */
    uint8_t limited;
} sky_speed_t;

void sky_speed_init(sky_speed_t *speed);
void sky_speed_reset(sky_speed_t *speed);
/* CPU0 上下文。返回实际接受的目标，非正值请求停车，设非零值不会自行启动。 */
uint16_t sky_speed_set_target_rpm(sky_speed_t *speed, int32_t rpm);
void sky_speed_step(sky_speed_t *speed, uint32_t now_us, uint8_t valid,
                    uint32_t measured_rpm, uint16_t applied_pm);

#endif
