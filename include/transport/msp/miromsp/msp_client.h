/*
 * msp_client.h — 客户端层（请求/应答 + RC 发送）
 *
 * 在 transport 之上提供"发一条命令、等它的回复"的语义：
 *   - 超时
 *   - 重试
 *   - 统计（成功/失败/超时次数）
 *
 * 线程模型：单实例单线程调用，不保证并发安全。
 * 多串口并存：各自一个 msp_client_t，互不干扰（无全局状态）。
 */
#ifndef MIROMSP_CLIENT_H
#define MIROMSP_CLIENT_H

#include <stdint.h>
#include "miromsp/msp_proto.h"
#include "miromsp/msp_io.h"

typedef struct {
    uint32_t tx;          /* 发出的请求数 */
    uint32_t rx;          /* 收到的有效帧数 */
    uint32_t timeout;     /* 超时次数 */
    uint32_t bad_frame;   /* 校验失败帧数 */
    uint32_t retries;     /* 实际重试次数 */
} msp_stats_t;

typedef struct {
    msp_io_t     io;
    msp_parser_t parser;
    msp_stats_t  stats;

    int          timeout_ms;   /* 每次发送完成后的接收预算；无关数据不续期，不含发送/清缓冲 */
    int          retries;      /* 失败重试次数（0=不重试） */
    int          flush_before; /* 每次请求前是否清缓冲 */
} msp_client_t;

/* 打开设备并初始化。返回 0 成功。 */
int msp_client_open(msp_client_t *c, const char *dev, int baud);
void msp_client_close(msp_client_t *c);

/* 只发不等。返回发送字节数，<0 错误。 */
int msp_client_send(msp_client_t *c, uint8_t cmd,
                    const uint8_t *payload, uint8_t len);

/*
 * 发一条请求并等回复（cmd 相同的帧）。
 * 成功返回 0，并把回复写入 *resp（可为 NULL）。
 * 超时返回 -1，参数错误返回 -2。
 */
int msp_client_request(msp_client_t *c, uint8_t cmd,
                       const uint8_t *payload, uint8_t len,
                       msp_frame_t *resp);

/* MSPv2 request/reply for 16-bit private commands. */
int msp_client_request_v2(msp_client_t *c, uint16_t cmd,
                          const uint8_t *payload, uint16_t len,
                          msp2_frame_t *resp);

/* Send positional channel values verbatim; caller must verify FC RX mapping.
 * For current AETR1234: roll, pitch, throttle, yaw, AUX1... */
int msp_client_send_rc(msp_client_t *c, const uint16_t *chans, int nchan);

/* 清空统计 */
void msp_client_reset_stats(msp_client_t *c);

#endif /* MIROMSP_CLIENT_H */
