#ifndef SKY_TIME_H
#define SKY_TIME_H

#include <stdint.h>

/* CPU0 初始化后使用。微秒时间戳自然回绕，间隔使用 sky_age_us()。 */
void sky_time_init(void);
uint8_t sky_time_ready(void);
uint32_t sky_time_us(void);

#endif
