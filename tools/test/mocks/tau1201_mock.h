#ifndef TAU1201_MOCK_H
#define TAU1201_MOCK_H

#include "code/bsp/sky_tau1201.h"

typedef struct {
    const char *stream;
    unsigned reads;
    uint8_t ready;
    uint8_t fail;
    uint8_t chunk;
} gps_mock_t;

extern gps_mock_t gps_mock;

#endif
