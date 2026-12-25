#ifndef SKY_REPLAY_LINE_H
#define SKY_REPLAY_LINE_H

#include <stdint.h>
#include <string.h>

/* 两种回放共用的整数字段。只在上一行发送完毕后复用缓冲区，预留 CR LF。 */
static inline void sky_replay_field(char *line, unsigned capacity, uint16_t *length,
                                    const char *name, int32_t value)
{
    char digits[10];
    unsigned n = 0u;
    uint32_t magnitude = value < 0 ? 0u - (uint32_t)value : (uint32_t)value;
    do {
        digits[n++] = (char)('0' + magnitude % 10u);
        magnitude /= 10u;
    } while (magnitude);
    if (*length + strlen(name) + n + 3u > capacity) { return; }
    while (*name) { line[(*length)++] = *name++; }
    if (value < 0) { line[(*length)++] = '-'; }
    while (n) { line[(*length)++] = digits[--n]; }
}

#endif
