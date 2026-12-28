#include "code/safety/sky_gate.h"
#include "code/actuator/sky_servo.h"
#include "code/common/sky_stamp.h"

void sky_gate_center_steering(sky_gate_t *gate)
{
    gate->cmd.steer_us = SKY_SERVO_CENTER_US;
    gate->steer_limited = 0u;
}

static void trip(sky_gate_t *gate, uint32_t now_us, sky_fault_t reason)
{
    if (gate->fault == SKY_FAULT_NONE)
    {
        gate->fault = reason;
        gate->fault_us = now_us;
    }
    gate->cmd.drive_mode = SKY_DRIVE_DISABLED;
    gate->cmd.drive_value = 0;
    sky_gate_center_steering(gate);
    gate->limited = 0u;
}

void sky_gate_ground_fault(sky_gate_t *gate, uint32_t now_us)
{
    trip(gate, now_us, SKY_FAULT_GROUND_OBSERVATION);
}

void sky_gate_check(sky_gate_t *gate, uint32_t now_us, uint8_t clock_ok, uint8_t pwm_ok,
                    uint8_t servo_ok, uint8_t stopping)
{
    if (!clock_ok)
    {
        trip(gate, now_us, SKY_FAULT_CLOCK);
    }
    else if (!pwm_ok)
    {
        trip(gate, now_us, SKY_FAULT_PWM_INIT);
    }
    else if (!servo_ok)
    {
        trip(gate, now_us, SKY_FAULT_SERVO_INIT);
    }
    else if ((gate->cmd.drive_mode == SKY_DRIVE_ENABLED || stopping ||
              (gate->cmd.steer_us && gate->cmd.steer_us != SKY_SERVO_CENTER_US)) &&
             !sky_fresh_ms(now_us, gate->cmd.t_publish_us, SKY_AGE_CONTROL_MS))
    {
        trip(gate, now_us, SKY_FAULT_TIMEOUT);
    }
}

void sky_gate_check_speed(sky_gate_t *gate, uint32_t now_us, const sky_speed_t *speed,
                          const sky_bldc_feedback_t *fb)
{
    const sky_motor_direction_t expected = SKY_SPEED_EXPECT_REVERSE ? SKY_DIR_REVERSE : SKY_DIR_FORWARD;
    if (!fb->clock_hz)
    {
        trip(gate, now_us, SKY_FAULT_FB_INIT);
    }
    else if (fb->valid && fb->direction != expected)
    {
        trip(gate, now_us, SKY_FAULT_DIRECTION);
    }
    else if (speed->mode == SKY_SPEED_PI && !fb->valid)
    {
        trip(gate, now_us, SKY_FAULT_FB_LOST);
    }
    else if (speed->mode == SKY_SPEED_START && !fb->valid &&
             sky_age_us(now_us, speed->started_us) >=
             (speed->timed_timeout_ms ? speed->timed_timeout_ms : SKY_SPEED_START_TIMEOUT_MS) * 1000u)
    {
        trip(gate, now_us, SKY_FAULT_START_TIMEOUT);
    }
}

uint8_t sky_gate_acknowledge(sky_gate_t *gate, uint8_t healthy, uint16_t applied_pm)
{
    /* 初始化错误需要重新上电自检。可恢复故障须先恢复周期且已经执行零指令。 */
    uint8_t recoverable = gate->fault == SKY_FAULT_TIMEOUT || gate->fault == SKY_FAULT_START_TIMEOUT ||
                          gate->fault == SKY_FAULT_FB_LOST || gate->fault == SKY_FAULT_DIRECTION ||
                          gate->fault == SKY_FAULT_GROUND_OBSERVATION;
    if (!recoverable || !healthy || applied_pm != 0u ||
        gate->cmd.drive_mode != SKY_DRIVE_DISABLED || gate->cmd.drive_value != 0)
    {
        return 0u;
    }
    gate->fault = SKY_FAULT_NONE;
    return 1u;
}

void sky_gate_publish(sky_gate_t *gate, uint32_t now_us, sky_app_state_t state,
                      uint8_t stop, uint16_t requested_pm, int32_t steer_pm)
{
    sky_actuator_cmd_t *cmd = &gate->cmd;
    ++cmd->seq;
    cmd->t_publish_us = now_us;
    cmd->drive_mode = SKY_DRIVE_DISABLED;
    cmd->drive_value = 0;
    sky_gate_center_steering(gate);
    gate->limited = 0u;

    if (gate->fault != SKY_FAULT_NONE)
    {
        return;
    }
    if (state == SKY_APP_FAULT || (unsigned)state > SKY_APP_FAULT)
    {
        trip(gate, now_us, SKY_FAULT_APP);
        return;
    }
    if (stop || (state != SKY_APP_STANDBY && state != SKY_APP_RUN))
    {
        return;
    }

    /* 台架允许待机独立测试转向，电机仍须 RUN 授权。 */
    gate->steer_limited = steer_pm < -SKY_STEER_FULL || steer_pm > SKY_STEER_FULL;
    cmd->steer_us = sky_servo_target_us(steer_pm);
    if (state != SKY_APP_RUN || requested_pm == 0u)
    {
        return;
    }

    gate->limited = requested_pm > SKY_BENCH_MAX_PM;
    cmd->drive_mode = SKY_DRIVE_ENABLED;
    cmd->drive_value = gate->limited ? SKY_BENCH_MAX_PM : requested_pm;
}
