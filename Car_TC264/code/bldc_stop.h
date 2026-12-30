#ifndef BLDC_STOP_H
#define BLDC_STOP_H

#include <stdint.h>
#include "../../Common/protocol/sky_drive_pwm.h"

enum { BLDC_DRIVE = 0, BLDC_BRAKE = 1, BLDC_COAST = 2 };

/* 5000 counts per PWM period. At the receiver, a quantized 2 per mille
 * command is 8..10 counts. Only a live drive can enter coast; the initial
 * handshake cannot release a parked brake. Hold through the neutral tail
 * and READY, but never through an interlock, ADC takeover or link fault. */
static inline uint8_t bldc_stop_mode(uint8_t previous, uint16_t duty,
                                     uint8_t paired, int32_t rpm)
{
    if (duty > 10u) { return BLDC_DRIVE; }
    if (paired && (rpm > (int32_t)SKY_DRIVE_BRAKE_RPM || rpm < -(int32_t)SKY_DRIVE_BRAKE_RPM) &&
        (previous == BLDC_COAST || (previous == BLDC_DRIVE && duty >= 8u)))
    {
        return BLDC_COAST;
    }
    return BLDC_BRAKE;
}

#endif
