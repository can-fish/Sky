#ifndef COMMON_PROTOCOL_BYTES_H
#define COMMON_PROTOCOL_BYTES_H

#include <stdint.h>

/*
 * 显式小端序读写。
 * 两板都是 TriCore(LE)，本可以直接强转结构体，但协议层禁止这样做：
 *   1) TriCore 对非对齐访问会触发 Alignment trap（ARM 上只是变慢）；
 *   2) 结构体填充/对齐随编译器与选项变化，跨工程必错。
 * 所有跨板字段一律经过这里编解码。
 */

static inline uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static inline void wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static inline void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline int16_t rd_i16(const uint8_t *p) { return (int16_t)rd_le16(p); }
static inline int32_t rd_i32(const uint8_t *p) { return (int32_t)rd_le32(p); }
static inline void wr_i16(uint8_t *p, int16_t v) { wr_le16(p, (uint16_t)v); }
static inline void wr_i32(uint8_t *p, int32_t v) { wr_le32(p, (uint32_t)v); }

#endif /* COMMON_PROTOCOL_BYTES_H */
