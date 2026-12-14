#include "cobs.h"

size_t cobs_encode(const uint8_t *src, size_t len, uint8_t *dst, size_t cap)
{
    size_t out;
    size_t code_pos;
    unsigned code;
    size_t i;

    if (dst == NULL || (src == NULL && len != 0u) || cap < 2u) {
        return 0u;
    }

    out = 0u;
    code_pos = out++;      /* 预留第一个 code 字节 */
    code = 1u;

    for (i = 0; i < len; ++i) {
        if (src[i] == 0x00u) {
            dst[code_pos] = (uint8_t)code;
            if (out >= cap) {
                return 0u;
            }
            code_pos = out++;
            code = 1u;
        } else {
            if (out >= cap) {
                return 0u;
            }
            dst[out++] = src[i];
            ++code;
            if (code == 0xFFu) {
                dst[code_pos] = (uint8_t)code;
                if (out >= cap) {
                    return 0u;
                }
                code_pos = out++;
                code = 1u;
            }
        }
    }

    dst[code_pos] = (uint8_t)code;
    return out;
}

int cobs_decode(const uint8_t *src, size_t len, uint8_t *dst, size_t cap)
{
    size_t in = 0u;
    size_t out = 0u;

    if (src == NULL || dst == NULL || len == 0u) {
        return -1;
    }

    while (in < len) {
        unsigned code = src[in++];
        unsigned i;

        if (code == 0u) {
            return -1;
        }
        for (i = 1u; i < code; ++i) {
            if (in >= len || out >= cap) {
                return -1;
            }
            dst[out++] = src[in++];
        }
        if (code != 0xFFu && in < len) {
            if (out >= cap) {
                return -1;
            }
            dst[out++] = 0x00u;
        }
    }

    return (int)out;
}
