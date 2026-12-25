#ifndef SKY_ASCLIN_H
#define SKY_ASCLIN_H

#include <stdint.h>
#include "Asclin/Std/IfxAsclin.h"

/* 共用的有界 8N1 初始化。调用方选择引脚并独立开启所需方向。 */
uint8_t sky_asclin_init_8n1(Ifx_ASCLIN *uart, uint32_t baud);

#endif
