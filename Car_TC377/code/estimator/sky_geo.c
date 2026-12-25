#include "code/estimator/sky_geo.h"
#include <math.h>

#define LAT_LIMIT_E7       900000000
#define LON_LIMIT_E7      1800000000
#define UNITS_PER_DEG    10000000
/* 地球平均半径 6371 km：每 1e-7 度对应的弧长，mm。 */
#define MM_PER_UNIT         11.1194927f
#define DEG_TO_RAD           0.01745329252f
#define RAD_TO_CDEG          5729.5779513f
#define INT32_MAX_F          2147483520.0f
#define UINT32_MAX_F         4294967040.0f

uint8_t sky_geo_lat_valid(int32_t lat_e7)
{
    return lat_e7 >= -LAT_LIMIT_E7 && lat_e7 <= LAT_LIMIT_E7;
}

uint8_t sky_geo_lon_valid(int32_t lon_e7)
{
    return lon_e7 >= -LON_LIMIT_E7 && lon_e7 <= LON_LIMIT_E7;
}

static int32_t clamp_mm(float value)
{
    if (value > INT32_MAX_F) { return INT32_MAX; }
    if (value < (float)INT32_MIN) { return INT32_MIN; }
    return (int32_t)(value + (value < 0.0f ? -0.5f : 0.5f));
}

uint8_t sky_geo_to_target(int32_t lat_e7, int32_t lon_e7, int32_t target_lat_e7,
                          int32_t target_lon_e7, sky_geo_t *out)
{
    *out = (sky_geo_t){0};
    if (!sky_geo_lat_valid(lat_e7) || !sky_geo_lat_valid(target_lat_e7) ||
        !sky_geo_lon_valid(lon_e7) || !sky_geo_lon_valid(target_lon_e7))
    {
        return 0u;
    }

    /* 先做 64 位整数差，经度取最短弧，再把小差值换成浮点，避免大数相减的精度损失。 */
    int64_t d_lat = (int64_t)target_lat_e7 - lat_e7;
    int64_t d_lon = (int64_t)target_lon_e7 - lon_e7;
    if (d_lon > (int64_t)UNITS_PER_DEG * 180)
    {
        d_lon -= (int64_t)UNITS_PER_DEG * 360;
    }
    else if (d_lon <= -(int64_t)UNITS_PER_DEG * 180)
    {
        d_lon += (int64_t)UNITS_PER_DEG * 360;
    }
    int64_t mid = ((int64_t)lat_e7 + target_lat_e7) / 2;

    float north = (float)d_lat * MM_PER_UNIT;
    float east = (float)d_lon * MM_PER_UNIT *
                 cosf((float)mid * (DEG_TO_RAD / (float)UNITS_PER_DEG));
    float distance = sqrtf(north * north + east * east);

    out->north_mm = clamp_mm(north);
    out->east_mm = clamp_mm(east);
    out->distance_mm = distance >= UINT32_MAX_F ? UINT32_MAX : (uint32_t)(distance + 0.5f);
    if (north != 0.0f || east != 0.0f)
    {
        float deg = atan2f(east, north) * RAD_TO_CDEG;
        if (deg < 0.0f) { deg += 36000.0f; }
        uint32_t rounded = (uint32_t)(deg + 0.5f);
        out->bearing_cdeg = rounded >= 36000u ? 0u : (uint16_t)rounded;
        out->bearing_valid = 1u;
    }
    return 1u;
}
