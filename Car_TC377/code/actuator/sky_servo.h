#ifndef SKY_SERVO_H
#define SKY_SERVO_H

#include "code/actuator/sky_servo_config.h"
#include "code/common/sky_contracts.h"

/* 转向请求为行程千分比，负值左转、零回中、正值右转。 */
#define SKY_STEER_FULL 1000

typedef struct {
    uint16_t pulse_us; /* 最近写入的脉宽命令，不代表实测转角 */
    uint8_t ready;
} sky_servo_t;

uint16_t sky_servo_target_us(int32_t steer_pm);
void sky_servo_init(sky_servo_t *servo);
void sky_servo_apply(sky_servo_t *servo, uint32_t now_us, const sky_actuator_cmd_t *cmd);

#endif
