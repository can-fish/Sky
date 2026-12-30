#ifndef SKY_DRIVE_PWM_H
#define SKY_DRIVE_PWM_H

/* TC377 PWMIN command and TC264 capture use the same full-scale limit. */
#define SKY_DRIVE_PWM_MAX_PM 400u

/* After driving, 2 per mille requests zero torque before the 1 per mille
 * stop tail. The initial 1 -> 2 startup handshake stays unchanged. */
#define SKY_DRIVE_RELEASE_PM 2u
#define SKY_DRIVE_BRAKE_RPM 500u

#endif
