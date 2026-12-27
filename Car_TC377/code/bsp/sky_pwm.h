#ifndef SKY_PWM_H
#define SKY_PWM_H

#include <stdint.h>

/* V2.5 无刷 1，方向固定低。仅供电机适配器调用。 */
uint8_t sky_pwm_init(void);
/* Two carrier periods encode CPU0 progress independently of the torque request. */
static inline uint32_t sky_pwm_ticks(uint32_t nominal, uint8_t phase)
{
    return (nominal * (phase ? 108u : 92u) + 50u) / 100u;
}
void sky_pwm_set_duty_pm(uint16_t duty_pm, uint8_t phase);

#endif
