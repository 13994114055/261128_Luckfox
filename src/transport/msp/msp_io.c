/* msp_io.c — 串口传输层（POSIX termios） */
#include "miromsp/msp_io.h"

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>
#include <string.h>

static speed_t baud_to_speed(int baud)
{
    switch (baud) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default:     return 0;
    }
}

int msp_io_open(msp_io_t *io, const char *dev, int baud)
{
    if (!io || !dev) return -EINVAL;
    io->fd = -1;

    speed_t sp = baud_to_speed(baud);
    if (!sp) return -EINVAL;

    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return -errno;

    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) { int e = errno; close(fd); return -e; }

    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;

    if (cfsetispeed(&tio, sp) != 0 || cfsetospeed(&tio, sp) != 0) {
        int e = errno; close(fd); return -e;
    }
    if (tcsetattr(fd, TCSANOW, &tio) != 0) { int e = errno; close(fd); return -e; }
    tcflush(fd, TCIOFLUSH);

    io->fd = fd;
    return 0;
}

void msp_io_close(msp_io_t *io)
{
    if (io && io->fd >= 0) { close(io->fd); io->fd = -1; }
}

void msp_io_flush(msp_io_t *io)
{
    if (io && io->fd >= 0) tcflush(io->fd, TCIFLUSH);
}

int msp_io_write(msp_io_t *io, const uint8_t *buf, size_t len)
{
    if (!io || io->fd < 0 || !buf) return -EINVAL;

    size_t off = 0;
    while (off < len) {
        ssize_t n = write(io->fd, buf + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN) {
                fd_set wf; FD_ZERO(&wf); FD_SET(io->fd, &wf);
                struct timeval tv = { 0, 1000 };
                select(io->fd + 1, NULL, &wf, NULL, &tv);
                continue;
            }
            return -errno;
        }
        off += (size_t)n;
    }
    return (int)off;
}

int msp_io_read(msp_io_t *io, uint8_t *buf, size_t cap, int timeout_ms)
{
    if (!io || io->fd < 0 || !buf || !cap) return -EINVAL;

    fd_set rf;
    FD_ZERO(&rf);
    FD_SET(io->fd, &rf);
    struct timeval tv = { timeout_ms / 1000, (timeout_ms % 1000) * 1000 };

    int sel = select(io->fd + 1, &rf, NULL, NULL, &tv);
    if (sel < 0) return (errno == EINTR) ? 0 : -errno;
    if (sel == 0) return 0;               /* 超时 */

    ssize_t n = read(io->fd, buf, cap);
    if (n < 0) return (errno == EAGAIN || errno == EINTR) ? 0 : -errno;
    return (int)n;
}
