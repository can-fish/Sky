#ifndef SKY_SERVO_PWM_H
#define SKY_SERVO_PWM_H

#include <stdint.h>

/* 复用电机已开启的 GTM，P18-1 / P33.9 专用于转向。 */
uint8_t sky_servo_pwm_init(uint32_t frequency_hz, uint16_t center_us);
void sky_servo_pwm_write_us(uint16_t pulse_us);

/* 用实际 FXCLK2 计算比较值，先四舍五入再检查 TOM 的 16 位范围。 */
static inline uint32_t sky_servo_pwm_ticks(uint32_t clock_hz, uint16_t pulse_us)
{
    return (uint32_t)(((uint64_t)clock_hz * pulse_us + 500000u) / 1000000u);
}

#endif
