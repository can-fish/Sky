#ifndef COMMON_PROTOCOL_FRAME_H
#define COMMON_PROTOCOL_FRAME_H

#include <stddef.h>
#include <stdint.h>

/*
 * TC377 <-> TC264 线上帧（协议 v1）
 *
 *   线上字节 = COBS( header || payload || crc16 ) || 0x00
 *
 *   header 布局（解码后偏移）：
 *     0  version   u8   固定 0x01
 *     1  type      u8   见 messages.h
 *     2  len       u8   payload 字节数，v1 最大 16
 *     3  reserved  u8   固定 0
 *     4  seq       u16  该方向消息序号；SYNC 固定 0
 *     6  session_id u32 0 = 接收端尚无会话
 *    10  payload   len 字节
 *  10+len crc16    u16  覆盖 header + payload
 *
 * 多字节整数一律小端序、二补码。
 */

#define FRAME_VERSION      0x01u
#define FRAME_HEADER_LEN   10u
#define FRAME_MAX_PAYLOAD  16u
#define FRAME_CRC_LEN      2u
#define FRAME_MAX_DECODED  (FRAME_HEADER_LEN + FRAME_MAX_PAYLOAD + FRAME_CRC_LEN)          /* 28 */
#define FRAME_MAX_ENCODED  (FRAME_MAX_DECODED + (FRAME_MAX_DECODED / 254u) + 1u)          /* 29 */
#define FRAME_TERMINATOR   0x00u

/* frame_decode 返回码 */
#define FRAME_OK              0
#define FRAME_ERR_SHORT      -1   /* 解码后长度不足 */
#define FRAME_ERR_VERSION    -2
#define FRAME_ERR_LEN        -3   /* len 超过上限 */
#define FRAME_ERR_RESERVED   -4
#define FRAME_ERR_SIZE       -5   /* 长度与实际不符 */
#define FRAME_ERR_CRC        -6
#define FRAME_ERR_COBS       -7
#define FRAME_ERR_CAPACITY   -8

typedef struct {
    uint8_t  version;
    uint8_t  type;
    uint8_t  len;
    uint8_t  reserved;
    uint16_t seq;
    uint32_t session_id;
    uint8_t  payload[FRAME_MAX_PAYLOAD];
} frame_t;

/* 编码：返回线上长度（含 0x00 终止符）；0 = 失败 */
size_t frame_encode(const frame_t *f, uint8_t *out, size_t cap);

/* 解码：wire 不含终止符；返回 FRAME_OK 或负错误码 */
int frame_decode(const uint8_t *wire, size_t len, frame_t *out);

/* 流式接收：逐字节喂入，遇 0x00 出帧；超长自动丢弃并重同步 */
typedef struct {
    uint8_t  buf[FRAME_MAX_ENCODED];
    size_t   len;
    uint8_t  overflow;   /* 当前帧已超长，等待终止符后丢弃 */
    uint32_t oversize;   /* 超长帧累计计数，供诊断 */
} frame_stream_t;

void frame_stream_init(frame_stream_t *s);

/* 返回 1 = 产出一帧（写入 out）；0 = 继续接收；-1 = 本帧非法（已丢弃） */
int frame_stream_put(frame_stream_t *s, uint8_t byte, frame_t *out);

#endif /* COMMON_PROTOCOL_FRAME_H */
