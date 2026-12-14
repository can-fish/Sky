#include "frame.h"
#include "bytes.h"
#include "cobs.h"
#include "crc16.h"

#include <string.h>

size_t frame_encode(const frame_t *f, uint8_t *out, size_t cap)
{
    uint8_t raw[FRAME_MAX_DECODED];
    size_t  n = 0u;
    size_t  enc;
    uint16_t crc;

    if (f == NULL || out == NULL || f->len > FRAME_MAX_PAYLOAD || cap < 2u) {
        return 0u;
    }

    raw[n++] = f->version;
    raw[n++] = f->type;
    raw[n++] = f->len;
    raw[n++] = f->reserved;
    wr_le16(&raw[n], f->seq);
    n += 2u;
    wr_le32(&raw[n], f->session_id);
    n += 4u;

    if (f->len != 0u) {
        (void)memcpy(&raw[n], f->payload, f->len);
        n += f->len;
    }

    crc = crc16_ibm3740(raw, n);
    wr_le16(&raw[n], crc);
    n += 2u;

    enc = cobs_encode(raw, n, out, cap - 1u);
    if (enc == 0u || enc >= cap) {
        return 0u;
    }
    out[enc++] = FRAME_TERMINATOR;
    return enc;
}

int frame_decode(const uint8_t *wire, size_t len, frame_t *out)
{
    uint8_t raw[FRAME_MAX_DECODED];
    int     n;
    uint8_t plen;
    uint16_t crc_rx;
    uint16_t crc_calc;
    size_t  k;

    if (wire == NULL || out == NULL) {
        return FRAME_ERR_COBS;
    }

    n = cobs_decode(wire, len, raw, sizeof(raw));
    if (n < 0) {
        return FRAME_ERR_COBS;
    }
    if ((size_t)n < FRAME_HEADER_LEN + FRAME_CRC_LEN) {
        return FRAME_ERR_SHORT;
    }
    if (raw[0] != FRAME_VERSION) {
        return FRAME_ERR_VERSION;
    }
    plen = raw[2];
    if (plen > FRAME_MAX_PAYLOAD) {
        return FRAME_ERR_LEN;
    }
    if (raw[3] != 0u) {
        return FRAME_ERR_RESERVED;
    }
    if ((size_t)n != FRAME_HEADER_LEN + (size_t)plen + FRAME_CRC_LEN) {
        return FRAME_ERR_SIZE;
    }

    crc_rx   = rd_le16(&raw[(size_t)n - FRAME_CRC_LEN]);
    crc_calc = crc16_ibm3740(raw, (size_t)n - FRAME_CRC_LEN);
    if (crc_rx != crc_calc) {
        return FRAME_ERR_CRC;
    }

    out->version    = raw[0];
    out->type       = raw[1];
    out->len        = plen;
    out->reserved   = raw[3];
    out->seq        = rd_le16(&raw[4]);
    out->session_id = rd_le32(&raw[6]);
    for (k = 0u; k < FRAME_MAX_PAYLOAD; ++k) {
        out->payload[k] = 0u;
    }
    for (k = 0u; k < (size_t)plen; ++k) {
        out->payload[k] = raw[FRAME_HEADER_LEN + k];
    }

    return FRAME_OK;
}

void frame_stream_init(frame_stream_t *s)
{
    if (s == NULL) {
        return;
    }
    s->len      = 0u;
    s->overflow = 0u;
    s->oversize = 0u;
}

int frame_stream_put(frame_stream_t *s, uint8_t byte, frame_t *out)
{
    if (s == NULL || out == NULL) {
        return -1;
    }

    if (byte == FRAME_TERMINATOR) {
        int rc;

        if (s->overflow != 0u) {
            s->overflow = 0u;
            s->len = 0u;
            return -1;                      /* 超长帧结束，已重同步 */
        }
        if (s->len == 0u) {
            return 0;                       /* 空闲期连续 0x00，忽略 */
        }
        rc = frame_decode(s->buf, s->len, out);
        s->len = 0u;
        return (rc == FRAME_OK) ? 1 : -1;
    }

    if (s->len >= sizeof(s->buf)) {
        if (s->overflow == 0u) {
            s->overflow = 1u;
            s->oversize++;
        }
        return 0;                           /* 吞掉直到下一个终止符 */
    }
    s->buf[s->len++] = byte;
    return 0;
}
