/*
 * Common/protocol 主机测试。
 * 直接对标《项目总体架构》§3.6.3 协议 v1 的编解码样例：
 *   session 0x12345678 / CONTROL seq=4 / RUN_CURRENT / Iq=1.00A
 *   线下字节：01 10 04 00 04 00 78 56 34 12 02 00 64 00 48 C2
 *   线上字节：04 01 10 04 02 04 06 78 56 34 12 02 02 64 03 48 C2 00
 */

#include <stdio.h>
#include <string.h>

#include "bytes.h"
#include "cobs.h"
#include "crc16.h"
#include "frame.h"
#include "messages.h"

static int g_fail = 0;
static int g_pass = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        if (cond) {                                                     \
            g_pass++;                                                   \
        } else {                                                        \
            g_fail++;                                                   \
            printf("FAIL  %s:%d  %s\n", __FILE__, __LINE__, #cond);     \
        }                                                               \
    } while (0)

static void dump(const char *tag, const uint8_t *p, size_t n)
{
    size_t i;
    printf("      %s:", tag);
    for (i = 0; i < n; ++i) {
        printf(" %02X", p[i]);
    }
    printf("\n");
}

/* ---------- 1. CRC ---------- */
static void test_crc(void)
{
    const uint8_t s[] = "123456789";
    CHECK(crc16_ibm3740(s, 9) == 0x29B1u);
    CHECK(crc16_ibm3740(NULL, 0) == 0xFFFFu);
}

/* ---------- 2/3. 协议样例编解码 ---------- */
static void test_vector(void)
{
    static const uint8_t expect_wire[] = {
        0x04, 0x01, 0x10, 0x04, 0x02, 0x04, 0x06, 0x78, 0x56, 0x34, 0x12,
        0x02, 0x02, 0x64, 0x03, 0x48, 0xC2, 0x00
    };
    static const uint8_t expect_raw[] = {
        0x01, 0x10, 0x04, 0x00, 0x04, 0x00, 0x78, 0x56,
        0x34, 0x12, 0x02, 0x00, 0x64, 0x00, 0x48, 0xC2
    };

    control_t c;
    frame_t   f;
    frame_t   d;
    uint8_t   wire[FRAME_MAX_ENCODED + 1];
    uint8_t   raw[FRAME_MAX_DECODED];
    size_t    n;
    int       m;

    c.mode        = CTRL_MODE_RUN_CURRENT;
    c.reserved    = 0u;
    c.iq_ref_10ma = 100;              /* 10 mA 单位 -> 1.00 A */

    (void)memset(&f, 0, sizeof(f));
    f.version    = FRAME_VERSION;
    f.type       = MSG_CONTROL;
    f.len        = CTRL_LEN;
    f.reserved   = 0u;
    f.seq        = 4u;
    f.session_id = 0x12345678u;
    control_encode(&c, f.payload);

    n = frame_encode(&f, wire, sizeof(wire));
    CHECK(n == sizeof(expect_wire));
    if (n != sizeof(expect_wire) || memcmp(wire, expect_wire, sizeof(expect_wire)) != 0) {
        dump("expect", expect_wire, sizeof(expect_wire));
        dump("actual", wire, n);
    }
    CHECK(memcmp(wire, expect_wire, sizeof(expect_wire)) == 0);

    /* 线上帧去掉终止符后的 COBS 解码应等于线下字节 */
    m = cobs_decode(wire, n - 1u, raw, sizeof(raw));
    CHECK(m == (int)sizeof(expect_raw));
    CHECK(m == (int)sizeof(expect_raw) && memcmp(raw, expect_raw, sizeof(expect_raw)) == 0);

    /* 反向解码 */
    (void)memset(&d, 0, sizeof(d));
    CHECK(frame_decode(wire, n - 1u, &d) == FRAME_OK);
    CHECK(d.type == MSG_CONTROL);
    CHECK(d.len == CTRL_LEN);
    CHECK(d.seq == 4u);
    CHECK(d.session_id == 0x12345678u);

    {
        control_t cd = {0};
        CHECK(control_decode(d.payload, d.len, &cd) == 0);
        CHECK(cd.mode == CTRL_MODE_RUN_CURRENT);
        CHECK(cd.iq_ref_10ma == 100);
    }
}

/* ---------- 4. STATUS 编解码往返 ---------- */
static void test_status(void)
{
    status_t s;
    status_t d = {0};
    frame_t  f;
    frame_t  g;
    uint8_t  wire[FRAME_MAX_ENCODED + 1];
    uint8_t  payload[STAT_LEN];
    size_t   n;

    s.ack_seq      = 0xFFFEu;
    s.state        = STAT_STATE_ARMED;
    s.flags        = STAT_FLAG_ACK_VALID | STAT_FLAG_EN_PIN | STAT_FLAG_RPM_VALID;
    s.fault_bits   = FAULT_CMD_TIMEOUT;
    s.rpm          = -12345;
    s.iq_meas_10ma = -250;
    s.vbus_mv      = 12400u;
    s.temp_dc      = 456;
    status_encode(&s, payload);

    (void)memset(&f, 0, sizeof(f));
    f.version    = FRAME_VERSION;
    f.type       = MSG_STATUS;
    f.len        = STAT_LEN;
    f.seq        = 0u;
    f.session_id = 0xDEADBEEFu;
    (void)memcpy(f.payload, payload, STAT_LEN);

    n = frame_encode(&f, wire, sizeof(wire));
    CHECK(n > 0u);
    CHECK(frame_decode(wire, n - 1u, &g) == FRAME_OK);
    CHECK(status_decode(g.payload, g.len, &d) == 0);
    CHECK(d.ack_seq == s.ack_seq);
    CHECK(d.state == s.state);
    CHECK(d.flags == s.flags);
    CHECK(d.fault_bits == s.fault_bits);
    CHECK(d.rpm == s.rpm);
    CHECK(d.iq_meas_10ma == s.iq_meas_10ma);
    CHECK(d.vbus_mv == s.vbus_mv);
    CHECK(d.temp_dc == s.temp_dc);
}

/* ---------- 5. 含连续 0x00 的负载 ---------- */
static void test_zero_payload(void)
{
    frame_t f;
    frame_t d;
    uint8_t wire[FRAME_MAX_ENCODED + 1];
    uint8_t wire2[FRAME_MAX_ENCODED + 1];
    size_t  n;

    (void)memset(&f, 0, sizeof(f));
    f.version    = FRAME_VERSION;
    f.type       = 0x7Fu;
    f.len        = 12u;
    f.seq        = 0u;
    f.session_id = 0u;                 /* 全零 */
    n = frame_encode(&f, wire, sizeof(wire));
    CHECK(n > 0u);

    /* 终止符只允许出现在末尾 */
    CHECK(memchr(wire, 0x00, n - 1u) == NULL);
    CHECK(wire[n - 1u] == 0x00u);

    /* 往返一致 */
    CHECK(frame_decode(wire, n - 1u, &d) == FRAME_OK);
    CHECK(d.type == 0x7Fu);
    CHECK(d.len == 12u);
    CHECK(d.session_id == 0u);

    /* 编码具有确定性 */
    CHECK(frame_encode(&f, wire2, sizeof(wire2)) == n);
    CHECK(memcmp(wire, wire2, n) == 0);
}

/* ---------- 6. 流式解析：分片 / 粘连 / 噪声 ---------- */
static void test_stream(void)
{
    control_t c;
    frame_t   f;
    frame_t   out;
    frame_t   d;
    uint8_t   wire[FRAME_MAX_ENCODED + 1];
    size_t    n;
    size_t    i;
    int       got = 0;
    int       rc;
    frame_stream_t st;

    c.mode        = CTRL_MODE_ARM_ZERO;
    c.reserved    = 0u;
    c.iq_ref_10ma = 0;

    (void)memset(&f, 0, sizeof(f));
    f.version    = FRAME_VERSION;
    f.type       = MSG_CONTROL;
    f.len        = CTRL_LEN;
    f.seq        = 1u;
    f.session_id = 0x01020304u;
    control_encode(&c, f.payload);

    n = frame_encode(&f, wire, sizeof(wire));
    CHECK(n > 0u);

    /* 6.1 逐字节喂入 */
    frame_stream_init(&st);
    for (i = 0; i < n; ++i) {
        rc = frame_stream_put(&st, wire[i], &out);
        if (rc == 1) {
            got++;
            CHECK(frame_decode(wire, n - 1u, &d) == FRAME_OK);
            CHECK(out.seq == 1u);
            CHECK(out.session_id == 0x01020304u);
        }
    }
    CHECK(got == 1);

    /* 6.2 两帧粘连 */
    frame_stream_init(&st);
    got = 0;
    for (i = 0; i < n; ++i) {
        if (frame_stream_put(&st, wire[i], &out) == 1) { got++; }
    }
    for (i = 0; i < n; ++i) {
        if (frame_stream_put(&st, wire[i], &out) == 1) { got++; }
    }
    CHECK(got == 2);

    /* 6.3 前置噪声（含 0x00）后仍能同步 */
    frame_stream_init(&st);
    got = 0;
    CHECK(frame_stream_put(&st, 0x00u, &out) == 0);
    CHECK(frame_stream_put(&st, 0x00u, &out) == 0);
    CHECK(frame_stream_put(&st, 0x5Au, &out) == 0);
    CHECK(frame_stream_put(&st, 0x00u, &out) == -1);   /* 残帧被丢弃 */
    for (i = 0; i < n; ++i) {
        if (frame_stream_put(&st, wire[i], &out) == 1) { got++; }
    }
    CHECK(got == 1);
}

/* ---------- 7. 错误拒绝 ---------- */
static void test_reject(void)
{
    control_t c;
    frame_t   f;
    frame_t   d;
    uint8_t   wire[FRAME_MAX_ENCODED + 1];
    uint8_t   bad[FRAME_MAX_ENCODED + 1];
    size_t    n;

    c.mode        = CTRL_MODE_RUN_CURRENT;
    c.reserved    = 0u;
    c.iq_ref_10ma = 100;

    (void)memset(&f, 0, sizeof(f));
    f.version    = FRAME_VERSION;
    f.type       = MSG_CONTROL;
    f.len        = CTRL_LEN;
    f.seq        = 9u;
    f.session_id = 0x01020304u;
    control_encode(&c, f.payload);

    n = frame_encode(&f, wire, sizeof(wire));
    CHECK(n > 0u);

    (void)memcpy(bad, wire, n);
    bad[n - 2u] ^= 0x01u;                       /* 改 CRC */
    CHECK(frame_decode(bad, n - 1u, &d) == FRAME_ERR_CRC);

    (void)memcpy(bad, wire, n);
    bad[1] = 0x02u;                             /* 改版本 */
    CHECK(frame_decode(bad, n - 1u, &d) < 0);

    CHECK(frame_decode(wire, 2u, &d) < 0);      /* 过短 */

    /* 长度字段与内容不符：header 声明 len=5，实际只带 3 字节负载 */
    {
        uint8_t raw_len[FRAME_MAX_DECODED];
        uint8_t w2[FRAME_MAX_ENCODED + 1];
        size_t  n2;
        size_t  rn = 0u;

        raw_len[rn++] = FRAME_VERSION;
        raw_len[rn++] = MSG_CONTROL;
        raw_len[rn++] = 5u;                       /* 声明 5 */
        raw_len[rn++] = 0u;
        wr_le16(&raw_len[rn], 9u);
        rn += 2u;
        wr_le32(&raw_len[rn], 0x01020304u);
        rn += 4u;
        raw_len[rn++] = 0x02u;                    /* 实际只给 3 字节 */
        raw_len[rn++] = 0x00u;
        raw_len[rn++] = 0x64u;
        wr_le16(&raw_len[rn], 0u);                /* 假 CRC，先撞长度检查 */
        rn += 2u;

        n2 = cobs_encode(raw_len, rn, w2, sizeof(w2) - 1u);
        CHECK(n2 > 0u);
        w2[n2] = 0x00u;
        CHECK(frame_decode(w2, n2, &d) == FRAME_ERR_SIZE);
    }
}

/* ---------- 8. 序号回绕 ---------- */
static void test_seq(void)
{
    CHECK(seq_is_newer(5u, 4u) == 1);
    CHECK(seq_is_newer(4u, 4u) == 0);
    CHECK(seq_is_newer(0u, 0xFFFFu) == 1);
    CHECK(seq_is_newer(4u, 5u) == 0);
    CHECK(seq_is_newer(0x8001u, 0u) == 0);
}

int main(void)
{
    printf("== Common/protocol host test ==\n");
    test_crc();
    test_vector();
    test_status();
    test_zero_payload();
    test_stream();
    test_reject();
    test_seq();
    printf("== pass %d, fail %d ==\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
