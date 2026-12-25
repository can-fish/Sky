#ifndef SKY_IMU660RA_MOCK_H
#define SKY_IMU660RA_MOCK_H

#include "code/bsp/sky_imu660ra.h"

typedef struct {
    uint8_t online;
    uint8_t id;
    uint8_t init_status;
    uint8_t ready;
    uint8_t hang;
    uint8_t corrupt_readback;
    uint8_t aborted;
    uint8_t reset;
    uint8_t prepared;
    uint8_t committed;
    uint8_t power;
    uint8_t setup[4];
    uint16_t bytes;
    uint16_t addr;
    int16_t raw[6];
    uint8_t *frame;
    uint8_t length;
    uint8_t left;
} mock_imu_t;

extern mock_imu_t mock_imu;

#endif
