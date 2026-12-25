#ifndef SKY_PWM_H
#define SKY_PWM_H

#include <stdint.h>

/* V2.5 无刷 1，方向固定低。仅供电机适配器调用。 */
uint8_t sky_pwm_init(void);
void sky_pwm_set_duty_pm(uint16_t duty_pm);  /* 千分比 */

#endif
