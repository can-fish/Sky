#include "sky_test.h"
#include "code/estimator/sky_gps.h"
#include "tau1201_mock.h"
#include <string.h>

static sky_gps_t gps;
static uint32_t now;
static const char rmc[] = "$GNRMC,070000.500,A,3114.123456,N,12129.654321,E,5.000,82.45,250626,,,A*77\r\n";
static const char gga[] = "$GNGGA,070000.50,3114.123456,N,12129.654321,E,1,12,0.9,20.0,M,0.0,M,,*76\r\n";

static void boot(void)
{
    now = UINT32_MAX - 3500u;
    gps_mock.ready = 1u;
    sky_gps_init(&gps, now);
}

static void tick(uint32_t dt)
{
    now += dt;
    sky_gps_poll(&gps, now);
}

static void send_stream(const char *p)
{
    gps_mock.stream = p;
    for (unsigned n = 0u; *gps_mock.stream && n < 512u; ++n) { tick(500u); }
    CHECK(!*gps_mock.stream, "bounded parser makes progress");
    gps_mock.stream = "";
}

static void sentence(const char *body)
{
    char line[192];
    unsigned check = 0u;
    for (const char *p = body; *p; ++p) { check ^= (unsigned char)*p; }
    snprintf(line, sizeof(line), "$%s*%02x\r\n", body, check);
    send_stream(line);
}

static void test_gga_rmc(void)
{
    for (uint8_t chunk = 1u; chunk <= SKY_GPS_FIFO_BYTES; ++chunk)
    {
        boot();
        gps_mock.chunk = chunk;
        tick(499u);
        CHECK(!gps_mock.reads && gps.state == SKY_GPS_WAIT, "no blocking read before first poll");
        tick(1u);
        CHECK(gps_mock.reads == 1u, "half-millisecond poll");
        send_stream(chunk % 2u ? gga : rmc);
        uint32_t timestamp = gps.t_sample_us;
        CHECK(gps.fix.valid && gps.seq == 1u && gps.fix.utc_ms == 25200500u, "single valid position");
        if (chunk % 2u) { CHECK(!gps.fix.speed_valid && !gps.fix.course_valid, "GGA alone has no motion"); }
        send_stream(chunk % 2u ? rmc : gga);
        CHECK(gps.fix.lat_e7 == 312353909 && gps.fix.lon_e7 == 1214942387, "degree-minute conversion");
        CHECK(gps.fix.speed_valid && gps.fix.speed_mm_s == 2572u &&
              gps.fix.course_valid && gps.fix.course_cdeg == 8245u, "knots to mm/s and true course");
        CHECK(gps.state == SKY_GPS_OK && gps.have_gga && gps.have_rmc && gps.fix.satellites == 12u &&
              gps.fix.quality == 1u && gps.t_sample_us == timestamp && gps.seq == 1u,
              "same UTC combines regardless of fragment size or arrival order");
        send_stream(rmc);
        CHECK(gps.seq == 1u && gps.t_sample_us == timestamp, "duplicate must not refresh");
        sentence("GNGGA,070001,3114.1,N,12129.6,E,2,08,1.0,1.0,M,0,M,,");
        CHECK(gps.seq == 2u && gps.fix.valid && !gps.fix.speed_valid && !gps.have_rmc,
              "new GGA cannot borrow speed from older RMC");
        send_stream(rmc);
        CHECK(gps.seq == 2u && !gps.fix.speed_valid, "late sentence cannot roll back UTC");
    }
}

static void test_fields(void)
{
    boot();
    sentence("XXRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,,,A");
    CHECK(gps.state == SKY_GPS_WAIT && !gps.seq, "ignore unrelated talker");
    send_stream("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n");
    CHECK(gps.fix.lat_e7 == 481173000 && gps.fix.lon_e7 == 115166667 &&
          gps.fix.speed_mm_s == 11524u && gps.fix.course_cdeg == 8440u, "legacy GP sentence");
    sentence("GNRMC,123520.1,A,3459.999999,S,17959.999999,W,1.00,359.999,250626,,,A");
    CHECK(gps.fix.lat_e7 == -350000000 && gps.fix.lon_e7 == -1800000000 &&
          gps.fix.course_valid && !gps.fix.course_cdeg, "south, west and rounding through north");
    sentence("GNRMC,123521,A,9000.000,N,18000.000,E,0.030,123.00,250626,,,A");
    CHECK(gps.fix.lat_e7 == 900000000 && gps.fix.lon_e7 == 1800000000 &&
          gps.fix.speed_mm_s == 15u && !gps.fix.course_valid, "low speed suppresses course only");
    sentence("GNRMC,123522,A,0000,N,00000,E,0,,250626,,,A");
    CHECK(gps.fix.valid && gps.fix.speed_valid && !gps.fix.speed_mm_s && !gps.fix.course_valid,
          "equator, prime meridian and stopped fix are valid");
    sentence("GNRMC,123523,A,0012.0000,N,00012.0000,E,,15.0,250626,,,D");
    CHECK(gps.fix.valid && !gps.fix.speed_valid && !gps.fix.course_valid, "missing speed not reported as zero");
    sentence("GNRMC,123524,A,0012.0000,N,00012.0000,E,10,,250626,,,D");
    CHECK(gps.fix.valid && gps.fix.speed_valid && !gps.fix.course_valid, "missing course not true north");
    sentence("GNRMC,123525,V,,,,,,,250626,,,N");
    CHECK(gps.state == SKY_GPS_NOFIX && !gps.fix.valid && !gps.fix.lat_e7 && !gps.fix.speed_mm_s,
          "V immediately invalidates and clears old readings");
    sentence("GNGGA,123525,3114.1,N,12129.6,E,1,08,1,1,M,1,M,,");
    CHECK(!gps.fix.valid, "invalid RMC wins same UTC");
    sentence("GNRMC,123526,A,3114.1,N,12129.6,E,1,2,250626,,,A");
    sentence("GNGGA,123526,,,,,0,00,99.9,,,,,,");
    CHECK(gps.state == SKY_GPS_NOFIX && !gps.fix.valid && !gps.fix.course_valid, "GGA loss wins same UTC");
    sentence("GNRMC,123527,A,3114.1,N,12129.6,E,1,2,250626,,,N");
    CHECK(!gps.fix.valid, "invalid mode rejected");
    sentence("GNRMC,,V,,,,,,,,,,N");
    CHECK(gps.state == SKY_GPS_NOFIX, "no clock before satellite acquisition");
}

static void test_bad_and_stale(void)
{
    static const char *const bad[] = {
        "GNRMC,070001,A,3160.1,N,12129.6,E,1,2,250626,,,A",
        "GNRMC,070001,A,9000.1,N,12129.6,E,1,2,250626,,,A",
        "GNRMC,070001,A,3114.1,N,18100.0,E,1,2,250626,,,A",
        "GNRMC,070001,A,3114.1,X,12129.6,E,1,2,250626,,,A",
        "GNRMC,246000,A,3114.1,N,12129.6,E,1,2,250626,,,A",
        "GNRMC,070001,A,3114.1,N,12129.6,E,1,360,250626,,,A",
        "GNRMC,070001,A,3114.1,N,12129.6,E,1e3,120,250626,,,A",
        "GNRMC,070001,A,3114.1,N,12129.6,E,-1,120,250626,,,A",
        "GNRMC,070001,A,3114.1,N,12129.6,E,99999999999999999,120,250626,,,A",
        "GNGGA,070001,3114.1,N,12129.6,E,1,123,1,1,M,1,M,,",
        "GNRMC,070001,A,,,,,,,,,,,,,,,,,,",
        "GNRMC,070001,A"
    };
    boot();
    send_stream("junk$GNRMC,123519,A*00\r\n$GPRMC,*ZZ\r\n");
    CHECK(gps.state == SKY_GPS_BAD && gps.bad_frames == 2u, "bad checksum and malformed hex");
    send_stream("garbage$GNRMC,partial");
    send_stream(rmc);
    CHECK(gps.fix.valid && gps.seq == 1u, "resync on new dollar sign");
    uint32_t timestamp = gps.t_sample_us;
    for (unsigned i = 0u; i < sizeof(bad)/sizeof(bad[0]); ++i)
    {
        sentence(bad[i]);
        CHECKV(gps.bad_frames == i+3u && gps.seq == 1u && gps.t_sample_us == timestamp,
               "invalid field ignored without freshness extension", i);
    }
    char too_long[160];
    memset(too_long, 'x', sizeof(too_long));
    too_long[0] = '$'; too_long[159] = '\0';
    uint32_t before = gps.bad_frames;
    send_stream(too_long);
    CHECK(gps.bad_frames == before + 1u && !gps.rx.used, "overlong input bounded");
    send_stream("$GNRMC,1235");
    tick(360000u);
    send_stream("19,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n");
    CHECK(gps.seq == 1u && gps.bad_frames == before + 2u, "partial line timeout");
    sentence("GNGSV,1,1,00");
    tick(SKY_GPS_TIMEOUT_MS * 1000u);
    CHECK(gps.state == SKY_GPS_STALE && !gps.fix.valid && !gps.fix.speed_valid &&
          !gps.fix.course_valid && !gps.fix.lat_e7, "stale values hidden");
    send_stream(gga);
    CHECK(gps.state == SKY_GPS_STALE, "frozen UTC cannot revive an expired fix");
    sentence("GNRMC,070001,A,3114.1,N,12129.6,E,3.6,2,250626,,,A");
    CHECK(gps.state == SKY_GPS_OK && gps.seq == 2u, "fresh UTC recovers");
}

static void test_time_and_io(void)
{
    boot();
    sentence("GNRMC,235959.900,A,3114.1,N,12129.6,E,1,2,250626,,,A");
    sentence("GNRMC,000000.000,A,3114.1,N,12129.6,E,1,3,260626,,,A");
    CHECK(gps.seq == 2u && gps.fix.utc_ms == 0u && gps.fix.course_cdeg == 300u, "UTC midnight");
    sentence("GNRMC,235959.900,A,3114.1,N,12129.6,E,1,2,250626,,,A");
    CHECK(gps.seq == 2u && !gps.fix.utc_ms, "reject late previous day");
    send_stream("$GNGGA,000000,");
    gps_mock.fail = 1u;
    tick(500u);
    CHECK(gps.state == SKY_GPS_IO && !gps.fix.valid && !gps.rx.used && gps.io_errors == 1u,
          "UART error flushes unfinished frame and invalidates position");
    send_stream(rmc);
    CHECK(gps.fix.valid, "receiver recovers after error");
    gps_mock.ready = 0u;
    sky_gps_init(&gps, now);
    tick(5000u);
    CHECK(!gps_mock.reads && gps.state == SKY_GPS_OFF && !gps.fix.valid, "no polling after init failure");
}

int main(void)
{
    puts("== TAU1201 GGA/RMC, fix status, coordinate conversion, timing and UART errors ==");
    test_gga_rmc();
    test_fields();
    test_bad_and_stale();
    test_time_and_io();
    return sky_test_result();
}
