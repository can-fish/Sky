#ifndef SKY_KEY_H
#define SKY_KEY_H

#include <stdint.h>

/* 位 0..3 与主控板 S2..S5 一一对应，1 表示按下。 */
#define SKY_KEY_DRIVE     0x01u
#define SKY_KEY_LEFT      0x02u
#define SKY_KEY_RIGHT     0x04u
#define SKY_KEY_CALIBRATE 0x08u

void sky_key_init(void);
uint8_t sky_key_read(void);

#endif
