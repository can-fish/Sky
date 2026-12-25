#include "code/actuator/sky_servo.h"
#include "code/bsp/sky_servo_pwm.h"
#include "code/common/sky_stamp.h"

uint16_t sky_servo_target_us(int32_t steer_pm)
{
    /* 先截断再反向，避免对 INT32_MIN 取负；左右行程分别标定。 */
    if (steer_pm < -SKY_STEER_FULL)
    {
        steer_pm = -SKY_STEER_FULL;
    }
    else if (steer_pm > SKY_STEER_FULL)
    {
        steer_pm = SKY_STEER_FULL;
    }
#if SKY_SERVO_REVERSED
    steer_pm = -steer_pm;
#endif
    uint32_t span = steer_pm < 0 ? SKY_SERVO_CENTER_US - SKY_SERVO_MIN_US
                                 : SKY_SERVO_MAX_US - SKY_SERVO_CENTER_US;
    uint32_t magnitude = (uint32_t)(steer_pm < 0 ? -steer_pm : steer_pm);
    uint32_t delta = (span * magnitude + 500u) / 1000u;
    return (uint16_t)(steer_pm < 0 ? SKY_SERVO_CENTER_US - delta : SKY_SERVO_CENTER_US + delta);
}

void sky_servo_init(sky_servo_t *servo)
{
    servo->ready = sky_servo_pwm_init(SKY_SERVO_HZ, SKY_SERVO_CENTER_US);
    servo->pulse_us = servo->ready ? SKY_SERVO_CENTER_US : 0u;
}

void sky_servo_apply(sky_servo_t *servo, uint32_t now_us, const sky_actuator_cmd_t *cmd)
{
    if (!servo->ready)
    {
        return;
    }

    uint16_t pulse_us = cmd->steer_us;
    if (!sky_fresh_ms(now_us, cmd->t_publish_us, SKY_AGE_CONTROL_MS) ||
        pulse_us < SKY_SERVO_MIN_US || pulse_us > SKY_SERVO_MAX_US)
    {
        pulse_us = SKY_SERVO_CENTER_US;
    }
    if (pulse_us != servo->pulse_us)
    {
        sky_servo_pwm_write_us(pulse_us);
        servo->pulse_us = pulse_us;
    }
}
