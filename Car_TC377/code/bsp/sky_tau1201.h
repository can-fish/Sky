#ifndef SKY_TAU1201_H
#define SKY_TAU1201_H

#include <stdint.h>
#include "code/bsp/sky_tau1201_config.h"

#define SKY_GPS_FIFO_BYTES 16u
#define SKY_GPS_LINE_BYTES 128u
#define SKY_GPS_NO_TIME UINT32_MAX

typedef struct {
    uint32_t utc_ms;       /* 当日 UTC 毫秒，用于关联同次定位 */
    int32_t lat_e7;        /* 十进制度 × 10^7，北纬为正 */
    int32_t lon_e7;        /* 东经为正 */
    uint32_t speed_mm_s;
    uint16_t course_cdeg;  /* 真北为 0，顺时针 */
    uint8_t valid;
    uint8_t speed_valid;
    uint8_t course_valid;
    uint8_t quality;       /* GGA 定位质量，0 表示无有效质量 */
    uint8_t satellites;
} sky_gps_fix_t;

typedef struct {
    char line[SKY_GPS_LINE_BYTES];
    uint32_t start_us;
    uint8_t used;
} sky_tau1201_t;

typedef enum { SKY_NMEA_NONE, SKY_NMEA_BAD, SKY_NMEA_GGA, SKY_NMEA_RMC } sky_nmea_t;

sky_nmea_t sky_tau1201_feed(sky_tau1201_t *rx, uint8_t byte, uint32_t now_us, sky_gps_fix_t *out);
uint8_t sky_tau1201_port_init(void);
/* 单次只读 FIFO 中现有的字节，最多 16 个。出错返回 -1 并清空 FIFO。 */
int sky_tau1201_port_read(uint8_t *data);

#endif
