#ifndef SKY_GEO_H
#define SKY_GEO_H

#include <stdint.h>

/* 局部东北平面投影结果。北、东分量与距离单位为 mm，方位角为真北 0、顺时针 [0, 36000)。 */
typedef struct {
    uint32_t distance_mm;
    int32_t north_mm;
    int32_t east_mm;
    uint16_t bearing_cdeg;
    uint8_t bearing_valid;   /* 位置与目标重合时为 0 */
} sky_geo_t;

uint8_t sky_geo_lat_valid(int32_t lat_e7);
uint8_t sky_geo_lon_valid(int32_t lon_e7);
/* 由当前位置指向目标，经纬度为十进制度 × 1e7。任一坐标越界时返回 0 并清零输出。 */
uint8_t sky_geo_to_target(int32_t lat_e7, int32_t lon_e7, int32_t target_lat_e7,
                          int32_t target_lon_e7, sky_geo_t *out);

#endif
