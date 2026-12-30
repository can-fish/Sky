#ifndef SKY_GATE_H
#define SKY_GATE_H

#include "code/common/sky_contracts.h"
#include "code/app/sky_app.h"
#include "code/actuator/sky_bldc_feedback.h"
#include "code/control/sky_speed.h"
#include "../../../Common/protocol/sky_drive_pwm.h"

/* 仅适用于当前固定方向的六步台架。 */
#define SKY_BENCH_MAX_PM SKY_DRIVE_PWM_MAX_PM
#if SKY_SPEED_MAX_PM > SKY_BENCH_MAX_PM
#error "Speed output exceeds bench limit"
#endif

typedef enum {
    SKY_FAULT_NONE = 0,
    SKY_FAULT_CLOCK,
    SKY_FAULT_PWM_INIT,
    SKY_FAULT_TIMEOUT,
    SKY_FAULT_APP,
    SKY_FAULT_SERVO_INIT,
    SKY_FAULT_FB_INIT,
    SKY_FAULT_START_TIMEOUT,
    SKY_FAULT_FB_LOST,
    SKY_FAULT_DIRECTION,
    SKY_FAULT_GROUND_OBSERVATION
} sky_fault_t;

typedef struct {
    sky_actuator_cmd_t cmd;   /* 唯一批准的目标，drive_value 单位为千分比 */
    sky_fault_t fault;        /* 当前锁存原因，故障确认后才允许清除 */
    uint32_t fault_us;
    uint8_t limited;
    uint8_t steer_limited;
} sky_gate_t;

/* 每次采样先检查上一份授权，不能先用本次时间戳刷新它。 */
void sky_gate_check(sky_gate_t *gate, uint32_t now_us, uint8_t clock_ok, uint8_t pwm_ok,
                    uint8_t servo_ok, uint8_t stopping);
void sky_gate_check_speed(sky_gate_t *gate, uint32_t now_us, const sky_speed_t *speed,
                          const sky_bldc_feedback_t *fb);
/* 两次控制发布之间可单独撤销转向，不得给电机授权续期。 */
void sky_gate_center_steering(sky_gate_t *gate);
void sky_gate_ground_fault(sky_gate_t *gate, uint32_t now_us);
void sky_gate_publish(sky_gate_t *gate, uint32_t now_us, sky_app_state_t state,
                      uint8_t stop, uint16_t requested_pm, int32_t steer_pm);
uint8_t sky_gate_acknowledge(sky_gate_t *gate, uint8_t healthy, uint16_t applied_pm);

#endif
