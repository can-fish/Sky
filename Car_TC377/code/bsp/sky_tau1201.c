#include "code/bsp/sky_tau1201.h"
#include "code/common/sky_stamp.h"
#include <string.h>

#define LINE_TIMEOUT_MS 350u

static int hex_value(char c)
{
    if (c >= '0' && c <= '9') { return c - '0'; }
    if (c >= 'A' && c <= 'F') { return c - 'A' + 10; }
    if (c >= 'a' && c <= 'f') { return c - 'a' + 10; }
    return -1;
}

static int digit(char c)
{
    return c >= '0' && c <= '9';
}

/* 只接受无符号十进制。width=0 时整数部分为 1..3 位，其他情况要求指定位数。
 * scale 为 10 的整数次幂。多余小数位仍检查字符，避免接受错误后缀。 */
static int decimal(const char *p, unsigned width, uint32_t scale, uint32_t *out)
{
    unsigned n = 0u;
    uint32_t v = 0u;
    while (digit(*p))
    {
        if (++n > (width ? width : 3u)) { return 0; }
        v = v * 10u + (uint32_t)(*p++ - '0');
    }
    if (!n || (width && n != width)) { return 0; }
    v *= scale;
    if (*p == '.')
    {
        ++p;
        if (!digit(*p)) { return 0; }
        while (digit(*p))
        {
            scale /= 10u;
            v += (uint32_t)(*p++ - '0') * scale;
        }
    }
    if (*p) { return 0; }
    *out = v;
    return 1;
}

static int parse_utc(const char *p, uint32_t *utc)
{
    uint32_t t;
    if (!decimal(p, 6u, 1000u, &t)) { return 0; }
    uint32_t hour = t / 10000000u;
    uint32_t minute = t / 100000u % 100u;
    uint32_t ms = t % 100000u;
    if (hour >= 24u || minute >= 60u || ms >= 60000u) { return 0; }
    *utc = (hour * 60u + minute) * 60000u + ms;
    return 1;
}

static int coordinate(const char *p, const char *hemisphere, int latitude, int32_t *value)
{
    unsigned width = latitude ? 2u : 3u;
    uint32_t limit = latitude ? 90u : 180u;
    uint32_t deg = 0u, minutes;
    for (unsigned i = 0u; i < width; ++i)
    {
        if (!digit(*p)) { return 0; }
        deg = deg * 10u + (uint32_t)(*p++ - '0');
    }
    if (!decimal(p, 2u, 10000000u, &minutes) || minutes >= 600000000u ||
        deg > limit || (deg == limit && minutes)) { return 0; }
    if (!hemisphere[0] || hemisphere[1]) { return 0; }
    int negative = hemisphere[0] == (latitude ? 'S' : 'W');
    if (!negative && hemisphere[0] != (latitude ? 'N' : 'E')) { return 0; }
    int32_t scaled = (int32_t)(deg * 10000000u + (minutes + 30u) / 60u);
    *value = negative ? -scaled : scaled;
    return 1;
}

static sky_nmea_t position(char **f, unsigned n, sky_nmea_t type, sky_gps_fix_t *out)
{
    sky_gps_fix_t fix = { .utc_ms = SKY_GPS_NO_TIME };
    unsigned first = type == SKY_NMEA_RMC ? 3u : 2u;
    if (n < 3u) { return SKY_NMEA_BAD; }
    if (*f[1] && !parse_utc(f[1], &fix.utc_ms)) { return SKY_NMEA_BAD; }

    if (type == SKY_NMEA_RMC)
    {
        if (strcmp(f[2], "A") && strcmp(f[2], "V")) { return SKY_NMEA_BAD; }
        fix.valid = f[2][0] == 'A';
        /* 兼容老版无模式字段。模拟、推算、无效模式均不当作卫星定位。 */
        if (n > 12u && *f[12] && strcmp(f[12], "A") && strcmp(f[12], "D")) { fix.valid = 0u; }
    }
    else
    {
        if (n < 8u || !digit(f[6][0]) || f[6][1]) { return SKY_NMEA_BAD; }
        fix.quality = (uint8_t)(f[6][0] - '0');
        fix.valid = fix.quality == 1u || fix.quality == 2u;
        if (*f[7])
        {
            if (!digit(f[7][0]) || (f[7][1] && (!digit(f[7][1]) || f[7][2]))) { return SKY_NMEA_BAD; }
            fix.satellites = (uint8_t)(f[7][0] - '0');
            if (f[7][1]) { fix.satellites = (uint8_t)(10u * fix.satellites + (uint32_t)(f[7][1] - '0')); }
        }
    }
    /* 未定位时经纬度、时间等字段可能为空。明确的失效句也要上报。 */
    if (!fix.valid) { *out = fix; return type; }
    if (fix.utc_ms == SKY_GPS_NO_TIME || n < first + 4u ||
        !coordinate(f[first], f[first+1u], 1, &fix.lat_e7) ||
        !coordinate(f[first+2u], f[first+3u], 0, &fix.lon_e7)) { return SKY_NMEA_BAD; }
    if (type == SKY_NMEA_RMC)
    {
        uint32_t value;
        if (n < 9u) { return SKY_NMEA_BAD; }
        if (*f[7])
        {
            if (!decimal(f[7], 0u, 1000u, &value)) { return SKY_NMEA_BAD; }
            /* 千分之一节 → mm/s，1 海里 = 1852 m。 */
            fix.speed_mm_s = (value * 1852u + 1800u) / 3600u;
            fix.speed_valid = 1u;
        }
        if (*f[8])
        {
            if (!decimal(f[8], 0u, 1000u, &value) || value >= 360000u) { return SKY_NMEA_BAD; }
            if (fix.speed_valid && fix.speed_mm_s >= SKY_GPS_MIN_COG_MM_S)
            {
                fix.course_cdeg = (uint16_t)(((value + 5u) / 10u) % 36000u);
                fix.course_valid = 1u;
            }
        }
    }
    *out = fix;
    return type;
}

/* 保留空字段。只对 RMC/GGA 解码，GSV 等消息不参与有效期计时。 */
static sky_nmea_t decode(char *line, unsigned length, sky_gps_fix_t *out)
{
    if (length < 7u) { return SKY_NMEA_NONE; }
    sky_nmea_t type;
    if (!memcmp(line + 3, "RMC", 3u)) { type = SKY_NMEA_RMC; }
    else if (!memcmp(line + 3, "GGA", 3u)) { type = SKY_NMEA_GGA; }
    else { return SKY_NMEA_NONE; }

    /* GN/GP/GL/GA/GB/GQ/GI，兼容早期北斗 BD 标识。 */
    if (!(line[1] == 'G' && strchr("NPLABQI", line[2])) &&
        !(line[1] == 'B' && line[2] == 'D')) { return SKY_NMEA_NONE; }
    if (length < 10u || line[6] != ',' || line[length - 3u] != '*') { return SKY_NMEA_BAD; }
    int high = hex_value(line[length - 2u]), low = hex_value(line[length - 1u]);
    if (high < 0 || low < 0) { return SKY_NMEA_BAD; }
    uint8_t checksum = 0u;
    for (unsigned i = 1u; i < length - 3u; ++i)
    {
        if (line[i] == '*') { return SKY_NMEA_BAD; }
        checksum ^= (uint8_t)line[i];
    }
    if (checksum != (uint8_t)(high * 16 + low)) { return SKY_NMEA_BAD; }

    char *field[18];
    unsigned n = 1u;
    field[0] = line + 1;
    line[length - 3u] = '\0';
    for (unsigned i = 6u; i < length - 3u; ++i)
    {
        if (line[i] == ',')
        {
            if (n == sizeof(field)/sizeof(field[0])) { return SKY_NMEA_BAD; }
            line[i] = '\0';
            field[n++] = line + i + 1u;
        }
    }
    return position(field, n, type, out);
}

sky_nmea_t sky_tau1201_feed(sky_tau1201_t *rx, uint8_t byte, uint32_t now_us, sky_gps_fix_t *out)
{
    if (byte == '$')
    {
        rx->used = 1u;
        rx->line[0] = '$';
        rx->start_us = now_us;
        return SKY_NMEA_NONE;
    }
    if (!rx->used) { return SKY_NMEA_NONE; }
    if (!sky_fresh_ms(now_us, rx->start_us, LINE_TIMEOUT_MS))
    {
        rx->used = 0u;
        return SKY_NMEA_BAD;
    }
    if (byte == '\r' || byte == '\n')
    {
        unsigned length = rx->used;
        rx->used = 0u;
        return decode(rx->line, length, out);
    }
    if (byte < 32u || byte > 126u || rx->used >= sizeof(rx->line))
    {
        rx->used = 0u;
        return SKY_NMEA_BAD;
    }
    rx->line[rx->used++] = (char)byte;
    return SKY_NMEA_NONE;
}
