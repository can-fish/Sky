#include "crc16.h"

uint16_t crc16_update(uint16_t crc, uint8_t byte)
{
    uint8_t i;

    crc ^= (uint16_t)((uint16_t)byte << 8);
    for (i = 0; i < 8u; ++i) {
        if ((crc & 0x8000u) != 0u) {
            crc = (uint16_t)((uint16_t)(crc << 1) ^ CRC16_POLY);
        } else {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t crc16_ibm3740(const uint8_t *data, size_t len)
{
    uint16_t crc = CRC16_INIT;
    size_t i;

    if (data == NULL) {
        return crc;
    }
    for (i = 0; i < len; ++i) {
        crc = crc16_update(crc, data[i]);
    }
    return crc;
}
