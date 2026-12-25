#include "tau1201_mock.h"

gps_mock_t gps_mock = { .ready = 1u };

uint8_t sky_tau1201_port_init(void)
{
    gps_mock = (gps_mock_t){ .ready = gps_mock.ready, .chunk = 6u, .stream = "" };
    return gps_mock.ready;
}

int sky_tau1201_port_read(uint8_t *data)
{
    ++gps_mock.reads;
    if (gps_mock.fail) { gps_mock.fail = 0u; return -1; }
    unsigned n = 0u;
    while (n < gps_mock.chunk && n < SKY_GPS_FIFO_BYTES && *gps_mock.stream)
    {
        data[n++] = (uint8_t)*gps_mock.stream++;
    }
    return (int)n;
}
