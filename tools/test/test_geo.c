#include "sky_test.h"
#include "code/estimator/sky_geo.h"
#include <math.h>
#include <limits.h>
#include <stdlib.h>

#define R_MM 6371000000.0
#define PI 3.14159265358979323846
/* 由平均半径独立换算的每 1e-7 度弧长，mm。 */
#define MM_PER_UNIT (R_MM * PI / 180.0 / 10000000.0)

static sky_geo_t geo;

/* 期望值由输入坐标按定义用双精度独立换算：north_units、east_units 为以 1e-7 度计的目标偏移，
 * 东向分量按两点中间纬度收缩。bearing 为期望方位角 cdeg，-1 表示两点重合、无方位角。 */
static void expect(const char *name, int32_t lat, int32_t lon, int32_t tlat, int32_t tlon,
                   double north_units, double east_units, int bearing)
{
    uint8_t ok = sky_geo_to_target(lat, lon, tlat, tlon, &geo);
    CHECK(ok, name);
    double mid = ((double)lat + (double)tlat) / 2.0 * 1e-7;
    double n = north_units * MM_PER_UNIT, e = east_units * MM_PER_UNIT * cos(mid * PI / 180.0);
    double distance = sqrt(n * n + e * e);
    CHECKV(labs((long)geo.north_mm - (long)llround(n)) <= 1, "north mm", geo.north_mm);
    CHECKV(labs((long)geo.east_mm - (long)llround(e)) <= 1, "east mm", geo.east_mm);
    CHECKV(llabs((long long)geo.distance_mm - llround(distance)) <= 2, "distance mm", (long)geo.distance_mm);
    if (bearing == -1)
    {
        CHECK(!geo.bearing_valid && !geo.bearing_cdeg, "no bearing for coincident points");
        return;
    }
    CHECK(geo.bearing_valid, "bearing available");
    if (bearing == INT_MIN)
    {
        /* 方位角由独立换算的分量给出。 */
        bearing = (int)llround(fmod(atan2(e, n) * 180.0 / PI * 100.0 + 36000.0, 36000.0));
    }
    int diff = (int)geo.bearing_cdeg - bearing;
    diff = (diff + 54000) % 36000 - 18000;
    CHECKV(abs(diff) <= 3, "bearing cdeg", geo.bearing_cdeg);
}

static void test_cardinals(void)
{
    const int32_t lat = 312353909, lon = 1214942387;
    expect("north", lat, lon, lat + 10000, lon, 10000.0, 0.0, 0);
    expect("south", lat, lon, lat - 10000, lon, -10000.0, 0.0, 18000);
    expect("east", lat, lon, lat, lon + 10000, 0.0, 10000.0, 9000);
    expect("west", lat, lon, lat, lon - 10000, 0.0, -10000.0, 27000);
}

static void test_diagonals(void)
{
    expect("north-east", 0, 0, 10000, 10000, 10000.0, 10000.0, 4500);
    expect("north-west", 0, 0, 10000, -10000, 10000.0, -10000.0, 31500);
    expect("south-east", 0, 0, -10000, 10000, -10000.0, 10000.0, 13500);
    expect("south-west", 0, 0, -10000, -10000, -10000.0, -10000.0, 22500);
    /* 高纬度东向收缩后不再是 45°，方位角由独立换算的分量给出。 */
    double mid = 60.0005 * PI / 180.0;
    expect("high-latitude diagonal", 600000000, 0, 600010000, 10000, 10000.0, 10000.0,
           (int)llround(atan2(cos(mid), 1.0) * 180.0 / PI * 100.0));
    mid = -33.8693 * PI / 180.0;
    expect("southern diagonal", -338688000, 1512153000, -338698000, 1512143000, -10000.0, -10000.0,
           (int)llround((atan2(-cos(mid), -1.0) * 180.0 / PI + 360.0) * 100.0));
}

static void test_coincident_and_hemispheres(void)
{
    expect("coincident", 312353909, 1214942387, 312353909, 1214942387, 0.0, 0.0, -1);
    expect("southern latitude", -338688000, 1512153000, -338678000, 1512153000, 10000.0, 0.0, 0);
    expect("western longitude", 407128000, -740061000, 407128000, -740051000, 0.0, 10000.0, 9000);
    expect("south of southern origin", -338688000, 1512153000, -338698000, 1512153000, -10000.0, 0.0, 18000);
    expect("west of western origin", 407128000, -740061000, 407128000, -740071000, 0.0, -10000.0, 27000);
    expect("crossing the equator", -10000, 1234567890, 10000, 1234567890, 20000.0, 0.0, 0);
    expect("crossing the prime meridian", 10000, -10000, -10000, 10000, -20000.0, 20000.0, 13500);
}

static void test_dateline(void)
{
    expect("east across 180", 0, 1799999000, 0, -1799999000, 0.0, 2000.0, 9000);
    expect("west across 180", 0, -1799999000, 0, 1799999000, 0.0, -2000.0, 27000);
    expect("east across 180 with latitude", 312353909, 1799999000, 312363909, -1799999000, 10000.0, 2000.0,
           INT_MIN);
    expect("across both 180 and the equator", -5000, 1799999500, 5000, -1799999500, 10000.0, 1000.0,
           INT_MIN);
    expect("one unit across 180", 0, 1799999999, 0, -1799999999, 0.0, 2.0, 9000);
    /* 靠近极点时同样的经度差对应的东向距离很小。 */
    uint8_t ok = sky_geo_to_target(890000000, 1799999000, 890000000, -1799999000, &geo);
    double e = 2000.0 * MM_PER_UNIT * cos(89.0 * PI / 180.0);
    CHECK(ok && labs((long)geo.east_mm - (long)llround(e)) <= 1 && geo.distance_mm == (uint32_t)geo.east_mm &&
          geo.bearing_cdeg == 9000u, "east offset shrinks near the pole");
    /* 东经 179.99985° 到西经 179.99995° 取跨越 180° 的 0.0002° 短弧，而非绕行 359.9998°。 */
    expect("short arc preferred", 312353909, 1799998500, 312353909, -1799999500, 0.0, 2000.0, 9000);
}

static void test_tiny_distance(void)
{
    expect("one unit north", 0, 0, 1, 0, 1.0, 0.0, 0);
    expect("one unit east", 0, 0, 0, 1, 0.0, 1.0, 9000);
    expect("one unit both", 0, 0, 1, 1, 1.0, 1.0, 4500);
    CHECK(sky_geo_to_target(0, 0, 1, 1, &geo) && geo.distance_mm == 16u, "rounded diagonal of two 11 mm legs");
    CHECK(sky_geo_to_target(312353909, 1214942387, 312353909, 1214942387 - 1, &geo) &&
          geo.distance_mm == 10u && geo.bearing_cdeg == 27000u, "one unit west at mid-latitude");
    /* 千万分之一度约为 1.1 cm，仍能分辨方向。 */
    CHECK(sky_geo_to_target(0, 0, 0, 10, &geo) && geo.distance_mm == 111u && geo.bearing_cdeg == 9000u,
          "ten units east");
}

static void test_bounds(void)
{
    CHECK(!sky_geo_to_target(900000001, 0, 0, 0, &geo) && !geo.distance_mm, "latitude above 90");
    CHECK(!sky_geo_to_target(-900000001, 0, 0, 0, &geo), "latitude below -90");
    CHECK(!sky_geo_to_target(0, 1800000001, 0, 0, &geo), "longitude above 180");
    CHECK(!sky_geo_to_target(0, -1800000001, 0, 0, &geo), "longitude below -180");
    CHECK(!sky_geo_to_target(0, 0, INT32_MAX, 0, &geo) && !geo.distance_mm && !geo.bearing_valid,
          "overflowing target latitude rejected with cleared output");
    CHECK(!sky_geo_to_target(0, 0, 0, INT32_MIN, &geo), "overflowing target longitude rejected");
    CHECK(!sky_geo_to_target(INT32_MIN, INT32_MAX, 0, 0, &geo), "overflowing position rejected");
    CHECK(sky_geo_lat_valid(900000000) && sky_geo_lat_valid(-900000000) && !sky_geo_lat_valid(900000001) &&
          sky_geo_lon_valid(1800000000) && sky_geo_lon_valid(-1800000000) && !sky_geo_lon_valid(-1800000001),
          "inclusive limits");
    CHECK(sky_geo_to_target(900000000, 1800000000, -900000000, -1800000000, &geo) &&
          geo.distance_mm == UINT32_MAX && geo.north_mm == INT32_MIN && geo.east_mm == 0,
          "extreme offsets saturate instead of wrapping");
}

static void test_overflow_and_range(void)
{
    /* 两个经度端点是同一子午线：64 位差值 3.6e9 回绕后为 0。 */
    CHECK(sky_geo_to_target(312353909, -1800000000, 312353909, 1800000000, &geo) &&
          !geo.distance_mm && !geo.bearing_valid && geo.east_mm == 0, "antimeridian endpoints coincide");
    CHECK(sky_geo_to_target(312353909, 1800000000, 312353909, -1800000000, &geo) && !geo.distance_mm,
          "symmetric wrap");
    double far = 450000000.0 * MM_PER_UNIT;
    CHECK(sky_geo_to_target(0, 0, 450000000, 0, &geo) && far > (double)UINT32_MAX &&
          geo.distance_mm == UINT32_MAX && geo.north_mm == INT32_MAX, "beyond 32-bit distance saturates");
    CHECK(sky_geo_to_target(0, 0, 10000000, 0, &geo) &&
          labs((long)geo.distance_mm - (long)llround(far / 45.0)) <= 2 && geo.north_mm > 111000000,
          "one degree of latitude fits the 32-bit range");
}

int main(void)
{
    puts("== V0.13 local north-east projection, bearing, wrap and limits ==");
    test_cardinals();
    test_diagonals();
    test_coincident_and_hemispheres();
    test_dateline();
    test_tiny_distance();
    test_bounds();
    test_overflow_and_range();
    return sky_test_result();
}
