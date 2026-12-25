#ifndef SKY_HEADING_CTRL_H
#define SKY_HEADING_CTRL_H

#include "code/control/sky_heading_ctrl_config.h"
#include "code/estimator/sky_attitude.h"
#include "code/estimator/sky_heading.h"

typedef enum {
    SKY_HCTRL_OFF, SKY_HCTRL_WAIT, SKY_HCTRL_AUTO, SKY_HCTRL_MANUAL, SKY_HCTRL_INVALID
} sky_hctrl_state_t;

typedef enum {
    SKY_HCTRL_NONE, SKY_HCTRL_DRIVE, SKY_HCTRL_OVERRIDE, SKY_HCTRL_RELEASE,
    SKY_HCTRL_IMU_LOST, SKY_HCTRL_NO_HEADING, SKY_HCTRL_LOW_SPEED,
    SKY_HCTRL_COAST_TIMEOUT, SKY_HCTRL_LARGE_ERROR, SKY_HCTRL_HOLD
} sky_hctrl_reason_t;

typedef struct {
    const sky_attitude_t *att;
    const sky_heading_t *heading;
    const sky_gps_t *gps;
    uint8_t running;       /* RUN 且无故障 */
    uint8_t drive_ready;   /* 有效前进反馈，速度 PI 已接管，方向键已解锁 */
    uint8_t manual;        /* 任一方向键按下，含双键冲突和消抖过程 */
    uint8_t control_due;   /* 只在 10 ms 节拍生成新的 PD 请求 */
    uint8_t hold;          /* 上层撤销自动转向，如导航停车、到达或失效 */
} sky_hctrl_input_t;

typedef struct {
    sky_hctrl_state_t state;
    sky_hctrl_reason_t reason;
    uint8_t enabled;
    uint8_t mode;
    uint8_t target_valid;
    uint16_t target_cdeg;
    int16_t error_cdeg;
    int16_t p_pm;
    int16_t d_pm;
    int16_t request_pm;    /* 自动请求，左负右正，经仲裁后才生效 */
    uint8_t limited;
    uint8_t release_pending;
    uint8_t large_error;
    uint32_t released_us;
    uint32_t yaw_ref;
    uint32_t last_seq;
} sky_heading_ctrl_t;

void sky_heading_ctrl_init(sky_heading_ctrl_t *c);
void sky_heading_ctrl_reset(sky_heading_ctrl_t *c);
/* CPU0 调用。切换到 FIXED，归一化到 [0, 36000)，设置目标本身不会使能或发车。 */
uint16_t sky_heading_ctrl_set_target(sky_heading_ctrl_t *c, int32_t cdeg);
/* 导航连续更新目标方位角。与人工设定不同，目标变化不解除大偏差锁存。 */
uint16_t sky_heading_ctrl_set_nav_target(sky_heading_ctrl_t *c, int32_t cdeg);
void sky_heading_ctrl_step(sky_heading_ctrl_t *c, const sky_hctrl_input_t *in, uint32_t now_us);

#endif
