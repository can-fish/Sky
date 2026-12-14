#ifndef COMMON_PROTOCOL_MESSAGES_H
#define COMMON_PROTOCOL_MESSAGES_H

#include "bytes.h"
#include "frame.h"

#include <stddef.h>
#include <stdint.h>

/* ---------- 消息类型 ---------- */
#define MSG_SYNC     0x01u   /* TC377 -> TC264，EN 低时 20 ms 重发，len=0 */
#define MSG_CONTROL  0x10u   /* TC377 -> TC264，10 ms，len=4 */
#define MSG_STATUS   0x20u   /* TC264 -> TC377，20 ms，len=16 */

/* ---------- CONTROL ---------- */
#define CTRL_LEN             4u
#define CTRL_MODE_DISARM     0u
#define CTRL_MODE_ARM_ZERO   1u
#define CTRL_MODE_RUN_CURRENT 2u
#define CTRL_MODE_CLEAR_FAULT 3u

typedef struct {
    uint8_t mode;
    uint8_t reserved;      /* 必须为 0 */
    int16_t iq_ref_10ma;   /* 单位 10 mA，仅 mode==RUN_CURRENT 可非零 */
} control_t;

static inline void control_encode(const control_t *c, uint8_t out[CTRL_LEN])
{
    out[0] = c->mode;
    out[1] = 0u;
    wr_i16(&out[2], c->iq_ref_10ma);
}

static inline int control_decode(const uint8_t *in, size_t len, control_t *c)
{
    if (in == NULL || c == NULL || len != CTRL_LEN || in[1] != 0u) {
        return -1;
    }
    c->mode        = in[0];
    c->reserved    = in[1];
    c->iq_ref_10ma = rd_i16(&in[2]);
    return 0;
}

/* ---------- STATUS ---------- */
#define STAT_LEN       16u
#define STAT_FLAG_ACK_VALID     0x01u
#define STAT_FLAG_EN_PIN        0x02u
#define STAT_FLAG_GATE_ENABLED  0x04u
#define STAT_FLAG_RPM_VALID     0x08u
#define STAT_FLAG_IQ_VALID      0x10u
#define STAT_FLAG_VBUS_VALID    0x20u
#define STAT_FLAG_TEMP_VALID    0x40u

#define STAT_STATE_DISABLED 0u
#define STAT_STATE_READY    1u
#define STAT_STATE_ARMED    2u
#define STAT_STATE_FAULT    3u

#define FAULT_OVERCURRENT   (1u << 0)
#define FAULT_UVBUS         (1u << 1)
#define FAULT_OVBUS         (1u << 2)
#define FAULT_OVERTEMP      (1u << 3)
#define FAULT_HALL          (1u << 4)
#define FAULT_CURRENT_SENSE (1u << 5)
#define FAULT_CMD_TIMEOUT   (1u << 6)
#define FAULT_DRIVER        (1u << 7)

typedef struct {
    uint16_t ack_seq;
    uint8_t  state;
    uint8_t  flags;
    uint16_t fault_bits;
    int32_t  rpm;
    int16_t  iq_meas_10ma;
    uint16_t vbus_mv;
    int16_t  temp_dc;      /* 0.1 °C */
} status_t;

static inline void status_encode(const status_t *s, uint8_t out[STAT_LEN])
{
    wr_le16(&out[0],  s->ack_seq);
    out[2] = s->state;
    out[3] = s->flags;
    wr_le16(&out[4],  s->fault_bits);
    wr_i32(&out[6],   s->rpm);
    wr_i16(&out[10],  s->iq_meas_10ma);
    wr_le16(&out[12], s->vbus_mv);
    wr_i16(&out[14],  s->temp_dc);
}

static inline int status_decode(const uint8_t *in, size_t len, status_t *s)
{
    if (in == NULL || s == NULL || len != STAT_LEN) {
        return -1;
    }
    s->ack_seq       = rd_le16(&in[0]);
    s->state         = in[2];
    s->flags         = in[3];
    s->fault_bits    = rd_le16(&in[4]);
    s->rpm           = rd_i32(&in[6]);
    s->iq_meas_10ma  = rd_i16(&in[10]);
    s->vbus_mv       = rd_le16(&in[12]);
    s->temp_dc       = rd_i16(&in[14]);
    return 0;
}

/* ---------- 序号比较（u16 回绕） ---------- */
/* 仅接受 1..32767 的新序号 */
static inline int seq_is_newer(uint16_t seq, uint16_t last)
{
    uint16_t delta = (uint16_t)(seq - last);
    return (delta != 0u) && (delta < 0x8000u);
}

#endif /* COMMON_PROTOCOL_MESSAGES_H */
