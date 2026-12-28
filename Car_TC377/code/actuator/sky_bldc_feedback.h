#ifndef SKY_BLDC_FEEDBACK_H
#define SKY_BLDC_FEEDBACK_H

#include <stdint.h>

typedef enum {
    SKY_FB_OFF = 0,  /* 捕获未初始化 */
    SKY_FB_WAIT,
    SKY_FB_SYNC,
    SKY_FB_OK,
    SKY_FB_STALE,
    SKY_FB_BAD,
    SKY_FB_GAP
} sky_feedback_state_t;

typedef enum {
    SKY_LOSS_NONE, SKY_LOSS_GAP, SKY_LOSS_STALE, SKY_LOSS_DIR, SKY_LOSS_STATUS,
    SKY_LOSS_CAPTURE, SKY_LOSS_WIDTH, SKY_LOSS_FREQ
} sky_loss_t;

typedef enum {
    SKY_DIR_UNKNOWN = 0,
    SKY_DIR_FORWARD,
    SKY_DIR_REVERSE
} sky_motor_direction_t;

/* CPU0 台架观测。无效时 rpm 和 frequency_hz 清零，不能据此判定停稳。 */
typedef struct {
    uint32_t clock_hz;
    uint32_t seq;          /* 读到合格的新周期时递增 */
    uint32_t t_sample_us;  /* CPU0 读取该周期的时刻，不是边沿发生时刻 */
    uint32_t frequency_hz;
    uint32_t rpm;          /* 电机转速模长，方向由 DIROUT 单独提供 */
    sky_motor_direction_t direction;
    sky_feedback_state_t state;
    uint8_t valid;
    uint8_t last_dir_high;
    uint8_t driver_diag, diag_candidate;
    uint8_t loss;
    uint32_t diag_us;
} sky_bldc_feedback_t;

void sky_bldc_feedback_init(sky_bldc_feedback_t *fb);
void sky_bldc_feedback_poll(sky_bldc_feedback_t *fb, uint32_t now_us, uint32_t periods);

#endif
