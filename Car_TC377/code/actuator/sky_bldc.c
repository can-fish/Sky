#include "code/actuator/sky_bldc.h"
#include "code/bsp/sky_pwm.h"
#include "code/common/sky_stamp.h"

#define RAMP_STEP_US      5000u   /* 从 1‰ 开始，每 5 ms 增加 1‰ */
#define STOP_PULSE_US     10000u

void sky_bldc_init(sky_bldc_t *motor)
{
    motor->entered_us = 0u;
    motor->duty_pm = 0u;
    motor->phase = 0u;
    motor->state = sky_pwm_init() ? SKY_BLDC_IDLE : SKY_BLDC_DISABLED;
}

void sky_bldc_step(sky_bldc_t *motor, uint32_t now_us, const sky_gate_t *gate)
{
    uint16_t duty_pm = 0u;
    const sky_actuator_cmd_t *cmd = &gate->cmd;
    uint8_t granted = cmd->drive_mode == SKY_DRIVE_ENABLED && cmd->drive_value > 0;

    /* 故障直接撤销 PWM。只有正常停车才允许执行原有的短脉冲过渡。 */
    if (gate->fault != SKY_FAULT_NONE || cmd->drive_value > (int32_t)SKY_BENCH_MAX_PM ||
        cmd->drive_value < 0 || (granted && !sky_fresh_ms(now_us, cmd->t_publish_us, SKY_AGE_CONTROL_MS)))
    {
        if (motor->state != SKY_BLDC_DISABLED)
        {
            motor->state = SKY_BLDC_IDLE;
        }
    }
    else if (!granted && (motor->state == SKY_BLDC_RAMP || motor->state == SKY_BLDC_HOLD))
    {
        motor->state = SKY_BLDC_STOPPING;
        motor->entered_us = now_us;
    }
    else if (granted && motor->state == SKY_BLDC_IDLE)
    {
        motor->state = SKY_BLDC_RAMP;
        motor->entered_us = now_us;
    }

    uint32_t elapsed = sky_age_us(now_us, motor->entered_us);
    switch (motor->state)
    {
        case SKY_BLDC_RAMP:
            if (elapsed < (uint32_t)cmd->drive_value * RAMP_STEP_US)
            {
                duty_pm = (uint16_t)(1u + elapsed / RAMP_STEP_US);
            }
            else
            {
                motor->state = SKY_BLDC_HOLD;
                motor->entered_us = now_us;
                duty_pm = (uint16_t)cmd->drive_value;
            }
            break;

        case SKY_BLDC_HOLD:
            duty_pm = (uint16_t)cmd->drive_value;
            break;

        case SKY_BLDC_STOPPING:
            /* 保留原台架停车过渡，让 TC264 先捕获 1‰，10 ms 后拉低。 */
            if (elapsed < STOP_PULSE_US)
            {
                duty_pm = 1u;
            }
            else
            {
                motor->state = SKY_BLDC_IDLE;
                motor->entered_us = now_us;
            }
            break;

        case SKY_BLDC_IDLE:
        case SKY_BLDC_DISABLED:
        default:
            break;
    }

    /* Only a new gate publication toggles the carrier. A free-running timer
       or repeated calls with the same command must never renew the lease. */
    uint8_t phase = duty_pm ? (uint8_t)(cmd->seq & 1u) : 0u;
    if (duty_pm != motor->duty_pm || (duty_pm && phase != motor->phase))
    {
        sky_pwm_set_duty_pm(duty_pm, phase);
        motor->phase = phase;
        motor->duty_pm = duty_pm;
    }
}
