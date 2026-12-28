#ifndef SKY_SERVO_CONFIG_H
#define SKY_SERVO_CONFIG_H

/* BDS200 台架试调初值，未按实物标定。装连杆前核对中位、频率及两侧行程。
 * 装车实测脉宽增加对应左转。两侧暂各扩大 25 us，仍需分侧标定。 */
#define SKY_SERVO_HZ          50u
#define SKY_SERVO_MIN_US    1375u
#define SKY_SERVO_CENTER_US 1500u
#define SKY_SERVO_MAX_US    1625u
#define SKY_SERVO_REVERSED     1

#if SKY_SERVO_HZ == 0 || SKY_SERVO_MIN_US == 0 || SKY_SERVO_MIN_US >= SKY_SERVO_CENTER_US || \
    SKY_SERVO_CENTER_US >= SKY_SERVO_MAX_US || SKY_SERVO_MAX_US > 65535u || \
    SKY_SERVO_MAX_US * SKY_SERVO_HZ >= 1000000u
#error "Invalid steering PWM range or frequency"
#endif
#if SKY_SERVO_REVERSED != 0 && SKY_SERVO_REVERSED != 1
#error "SKY_SERVO_REVERSED must be 0 or 1"
#endif

#endif
