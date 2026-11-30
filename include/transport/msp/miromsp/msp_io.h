/*
 * msp_io.h — 传输层（字节流）
 *
 * 只做三件事：打开串口、写入、读出。
 * 独立出来是为了：
 *   1) 单元测试可以塞一个 PTY / 内存管替代真实串口
 *   2) 将来换 USB / 网络 / 文件，不用动上层
 */
#ifndef MIROMSP_IO_H
#define MIROMSP_IO_H

#include <stdint.h>
#include <stddef.h>

typedef struct {
    int fd;
} msp_io_t;

/* 打开串口（8N1、raw、无流控）。返回 0 成功，负值为错误。 */
int  msp_io_open(msp_io_t *io, const char *dev, int baud);
void msp_io_close(msp_io_t *io);

/* 写满 len 字节。返回实际写入字节数，<0 为错误。 */
int  msp_io_write(msp_io_t *io, const uint8_t *buf, size_t len);

/* 最多等 timeout_ms，读最多 cap 字节。返回字节数，0=超时，<0 错误。 */
int  msp_io_read(msp_io_t *io, uint8_t *buf, size_t cap, int timeout_ms);

/* 清空接收缓冲（丢弃残留字节，避免解析器读到上一轮的尾巴） */
void msp_io_flush(msp_io_t *io);

#endif /* MIROMSP_IO_H */
