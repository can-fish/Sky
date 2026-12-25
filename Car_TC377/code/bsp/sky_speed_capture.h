#ifndef SKY_SPEED_CAPTURE_H
#define SKY_SPEED_CAPTURE_H

#include <stdint.h>

typedef enum {
    SKY_CAPTURE_NONE = 0,
    SKY_CAPTURE_NEW,
    SKY_CAPTURE_ERROR
} sky_capture_status_t;

typedef struct {
    uint32_t period_ticks;
    uint32_t high_ticks;
    uint8_t dir_high;
    sky_capture_status_t status;
} sky_speed_capture_t;

/* PWM 初始化之后调用，返回实际 TIM 计数频率，0 表示不可用。 */
uint32_t sky_speed_capture_init(void);
/* 每次只读最新的完整周期，不等待边沿。 */
sky_speed_capture_t sky_speed_capture_read(void);

#endif
