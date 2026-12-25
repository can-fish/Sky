#ifndef SKY_MINI_Z129_H
#define SKY_MINI_Z129_H

#include <stdint.h>
#include "code/bsp/sky_mini_z129_config.h"

typedef enum {
    SKY_Z129_NONE = 0,
    SKY_Z129_DATA,
    SKY_Z129_IO,
    SKY_Z129_CHECK,
    SKY_Z129_STALE
} sky_z129_result_t;

typedef struct {
    uint32_t started_us;
    uint16_t raw;
    uint8_t reg6;
    uint8_t phase;
} sky_z129_t;

/* 板级访问。每次立即返回，主机测试只替换这一层。 */
uint8_t sky_z129_port_init(void);
#if SKY_Z129_MODE == SKY_Z129_SPI
uint8_t sky_z129_port_send(uint16_t command);
#endif
sky_z129_result_t sky_z129_port_read(uint16_t *word);

uint8_t sky_z129_init(sky_z129_t *device);
sky_z129_result_t sky_z129_poll(sky_z129_t *device, uint32_t now_us);

#endif
