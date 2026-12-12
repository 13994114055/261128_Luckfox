/* msp_proto.c — 帧层实现 */
#include "miromsp/msp_proto.h"
#include <string.h>

enum { ST_IDLE = 0, ST_HDR_M, ST_HDR_DIR, ST_LEN, ST_CMD, ST_PAYLOAD, ST_CSUM };
enum { V2_IDLE = 0, V2_HDR_X, V2_HDR_DIR, V2_FLAGS, V2_CMD_LO, V2_CMD_HI,
       V2_LEN_LO, V2_LEN_HI, V2_PAYLOAD, V2_CRC };

void msp_parser_init(msp_parser_t *p)
{
    memset(p, 0, sizeof(*p));
    p->state = ST_IDLE;
}

uint8_t msp_crc8_dvb_s2(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (int i = 0; i < 8; i++)
        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    return crc;
}

size_t msp_encode(uint8_t dir, uint8_t cmd,
                  const uint8_t *payload, uint8_t len,
                  uint8_t *out, size_t cap)
{
    if (!out || cap < (size_t)(6 + len)) return 0;
    if (len && !payload) return 0;

    out[0] = '$';
    out[1] = 'M';
    out[2] = dir;
    out[3] = len;
    out[4] = cmd;

    uint8_t sum = len ^ cmd;
    for (uint8_t i = 0; i < len; i++) {
        out[5 + i] = payload[i];
        sum ^= payload[i];
    }
    out[5 + len] = sum;
    return (size_t)(6 + len);
}

int msp_parser_feed(msp_parser_t *p, uint8_t b, msp_frame_t *out)
{
    switch (p->state) {
    case ST_IDLE:
        if (b == '$') p->state = ST_HDR_M;
        break;

    case ST_HDR_M:
        p->state = (b == 'M') ? ST_HDR_DIR : (b == '$' ? ST_HDR_M : ST_IDLE);
        break;

    case ST_HDR_DIR:
        if (b == '<' || b == '>' || b == '!') {
            p->dir = b;
            p->state = ST_LEN;
        } else {
            p->state = (b == '$') ? ST_HDR_M : ST_IDLE;
        }
        break;

    case ST_LEN:
        p->len = b;
        p->sum = b;
        p->state = ST_CMD;
        break;

    case ST_CMD:
        p->cmd = b;
        p->sum ^= b;
        p->idx = 0;
        p->state = p->len ? ST_PAYLOAD : ST_CSUM;
        break;

    case ST_PAYLOAD:
        p->data[p->idx++] = b;
        p->sum ^= b;
        if (p->idx >= p->len) p->state = ST_CSUM;
        break;

    case ST_CSUM:
        p->state = ST_IDLE;
        if (b != p->sum) {
            ++p->checksum_errors;
            return 0;                       /* 校验失败：丢帧 */
        }
        if (out) {
            out->dir = p->dir;
            out->cmd = p->cmd;
            out->len = p->len;
            memcpy(out->data, p->data, p->len);
        }
        return 1;
    }
    return 0;
}

void msp2_parser_init(msp2_parser_t *p)
{
    memset(p, 0, sizeof(*p));
    p->state = V2_IDLE;
}

int msp2_parser_feed(msp2_parser_t *p, uint8_t b, msp2_frame_t *out)
{
    if (!p) return 0;
    switch (p->state) {
    case V2_IDLE:
        if (b == '$') p->state = V2_HDR_X;
        break;
    case V2_HDR_X:
        p->state = (b == 'X') ? V2_HDR_DIR : (b == '$' ? V2_HDR_X : V2_IDLE);
        break;
    case V2_HDR_DIR:
        if (b == '<' || b == '>' || b == '!') {
            p->dir = b;
            p->crc = 0;
            p->state = V2_FLAGS;
        } else p->state = (b == '$') ? V2_HDR_X : V2_IDLE;
        break;
    case V2_FLAGS:
        p->flags = b;
        p->crc = msp_crc8_dvb_s2(p->crc, b);
        p->state = V2_CMD_LO;
        break;
    case V2_CMD_LO:
        p->cmd = b;
        p->crc = msp_crc8_dvb_s2(p->crc, b);
        p->state = V2_CMD_HI;
        break;
    case V2_CMD_HI:
        p->cmd |= (uint16_t)b << 8;
        p->crc = msp_crc8_dvb_s2(p->crc, b);
        p->state = V2_LEN_LO;
        break;
    case V2_LEN_LO:
        p->len = b;
        p->crc = msp_crc8_dvb_s2(p->crc, b);
        p->state = V2_LEN_HI;
        break;
    case V2_LEN_HI:
        p->len |= (uint16_t)b << 8;
        p->crc = msp_crc8_dvb_s2(p->crc, b);
        p->idx = 0;
        if (p->len > MSP2_MAX_PAYLOAD) {
            p->state = V2_IDLE;
        } else {
            p->state = p->len ? V2_PAYLOAD : V2_CRC;
        }
        break;
    case V2_PAYLOAD:
        p->data[p->idx++] = b;
        p->crc = msp_crc8_dvb_s2(p->crc, b);
        if (p->idx >= p->len) p->state = V2_CRC;
        break;
    case V2_CRC:
        p->state = V2_IDLE;
        if (b != p->crc) return 0;
        if (out) {
            out->dir = p->dir;
            out->flags = p->flags;
            out->cmd = p->cmd;
            out->len = p->len;
            memcpy(out->data, p->data, p->len);
        }
        return 1;
    }
    return 0;
}

size_t msp2_encode(uint8_t dir, uint8_t flags, uint16_t cmd,
                   const uint8_t *payload, uint16_t len,
                   uint8_t *out, size_t cap)
{
    if (!out || len > MSP2_MAX_PAYLOAD || cap < (size_t)(9 + len) ||
        (len && !payload)) return 0;
    out[0] = '$'; out[1] = 'X'; out[2] = dir;
    out[3] = flags;
    out[4] = (uint8_t)(cmd & 0xff); out[5] = (uint8_t)(cmd >> 8);
    out[6] = (uint8_t)(len & 0xff); out[7] = (uint8_t)(len >> 8);
    uint8_t crc = 0;
    for (size_t i = 3; i < 8; ++i) crc = msp_crc8_dvb_s2(crc, out[i]);
    for (uint16_t i = 0; i < len; ++i) {
        out[8 + i] = payload[i];
        crc = msp_crc8_dvb_s2(crc, payload[i]);
    }
    out[8 + len] = crc;
    return (size_t)(9 + len);
}
