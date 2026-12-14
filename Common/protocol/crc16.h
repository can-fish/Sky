#ifndef COMMON_PROTOCOL_CRC16_H
#define COMMON_PROTOCOL_CRC16_H

#include <stddef.h>
#include <stdint.h>

/*
 * CRC-16/IBM-3740（即 CRC-16/CCITT-FALSE）
 *   poly   = 0x1021
 *   init   = 0xFFFF
 *   refin  = false, refout = false, xorout = 0x0000
 *   校验值：crc16_ibm3740("123456789", 9) == 0x29B1
 */
#define CRC16_INIT 0xFFFFu
#define CRC16_POLY 0x1021u

uint16_t crc16_update(uint16_t crc, uint8_t byte);
uint16_t crc16_ibm3740(const uint8_t *data, size_t len);

#endif /* COMMON_PROTOCOL_CRC16_H */
