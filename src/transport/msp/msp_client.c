/* msp_client.c — 请求/应答层 */
#include "miromsp/msp_client.h"

#include <string.h>
#include <errno.h>

int msp_client_open(msp_client_t *c, const char *dev, int baud)
{
    if (!c) return -EINVAL;
    memset(c, 0, sizeof(*c));
    c->timeout_ms   = 300;
    c->retries      = 2;
    c->flush_before = 1;

    int rc = msp_io_open(&c->io, dev, baud);
    if (rc != 0) return rc;

    msp_parser_init(&c->parser);
    return 0;
}

void msp_client_close(msp_client_t *c)
{
    if (c) msp_io_close(&c->io);
}

void msp_client_reset_stats(msp_client_t *c)
{
    if (c) memset(&c->stats, 0, sizeof(c->stats));
}

int msp_client_send(msp_client_t *c, uint8_t cmd,
                    const uint8_t *payload, uint8_t len)
{
    if (!c || c->io.fd < 0) return -EINVAL;

    uint8_t buf[MSP_FRAME_MAX];
    size_t n = msp_encode(MSP_DIR_TO_FC, cmd, payload, len, buf, sizeof(buf));
    if (!n) return -EINVAL;

    c->stats.tx++;
    return msp_io_write(&c->io, buf, n);
}

int msp_client_request(msp_client_t *c, uint8_t cmd,
                       const uint8_t *payload, uint8_t len,
                       msp_frame_t *resp)
{
    if (!c || c->io.fd < 0) return -2;

    for (int attempt = 0; attempt <= c->retries; attempt++) {
        if (c->flush_before) {
            msp_io_flush(&c->io);
            msp_parser_init(&c->parser);   /* 重试时重置解析状态 */
        }
        if (msp_client_send(c, cmd, payload, len) < 0) return -2;

        int remain = c->timeout_ms;
        msp_frame_t f;
        while (remain > 0) {
            uint8_t buf[256];
            int n = msp_io_read(&c->io, buf, sizeof(buf), remain > 50 ? 50 : remain);
            if (n < 0) return -2;
            remain -= (n > 0) ? 0 : 50;    /* 有数据就重置小片超时 */
            if (n == 0) continue;

            for (int i = 0; i < n; i++) {
                if (msp_parser_feed(&c->parser, buf[i], &f)) {
                    c->stats.rx++;
                    if (f.cmd == cmd) {
                        if (resp) *resp = f;
                        return 0;
                    }
                    /* 别的帧（比如周期遥测）忽略 */
                }
            }
        }
        c->stats.timeout++;
        if (attempt < c->retries) c->stats.retries++;
    }
    return -1;
}

int msp_client_request_v2(msp_client_t *c, uint16_t cmd,
                          const uint8_t *payload, uint16_t len,
                          msp2_frame_t *resp)
{
    if (!c || c->io.fd < 0 || len > MSP2_MAX_PAYLOAD) return -2;
    uint8_t tx[MSP2_FRAME_MAX];
    size_t tx_len = msp2_encode(MSP_DIR_TO_FC, 0, cmd, payload, len,
                                tx, sizeof(tx));
    if (!tx_len) return -2;

    for (int attempt = 0; attempt <= c->retries; ++attempt) {
        if (c->flush_before) msp_io_flush(&c->io);
        if (msp_io_write(&c->io, tx, tx_len) < 0) return -2;
        c->stats.tx++;

        msp2_parser_t parser;
        msp2_parser_init(&parser);
        int remain = c->timeout_ms;
        while (remain > 0) {
            uint8_t buf[256];
            int slice = remain > 50 ? 50 : remain;
            int n = msp_io_read(&c->io, buf, sizeof(buf), slice);
            if (n < 0) return -2;
            remain -= (n > 0) ? 0 : slice;
            if (n == 0) continue;
            for (int i = 0; i < n; ++i) {
                msp2_frame_t f;
                if (msp2_parser_feed(&parser, buf[i], &f)) {
                    c->stats.rx++;
                    if (f.cmd == cmd) {
                        if (resp) *resp = f;
                        return 0;
                    }
                }
            }
        }
        c->stats.timeout++;
        if (attempt < c->retries) c->stats.retries++;
    }
    return -1;
}

int msp_client_send_rc(msp_client_t *c, const uint16_t *chans, int nchan)
{
    if (!c || !chans || nchan <= 0 || nchan > 16) return -EINVAL;

    uint8_t payload[32];
    for (int i = 0; i < nchan; i++) {
        payload[i * 2]     = (uint8_t)(chans[i] & 0xFF);
        payload[i * 2 + 1] = (uint8_t)(chans[i] >> 8);
    }
    return msp_client_send(c, MSP_SET_RAW_RC, payload, (uint8_t)(nchan * 2));
}
