#define _FILE_OFFSET_BITS 64
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif

#include "v4l2_raw10.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static int xioctl(int fd, unsigned long request, void *arg)
{
    int result;
    do {
        result = ioctl(fd, request, arg);
    } while (result < 0 && errno == EINTR);
    return result;
}

static uint64_t monotonic_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL +
           (uint64_t)ts.tv_nsec / 1000ULL;
}

static void unmap_buffers(V4l2Raw10Camera *camera)
{
    if (!camera || !camera->buffers) return;
    for (uint32_t i = 0; i < camera->buffer_count; ++i) {
        if (camera->buffers[i].address &&
            camera->buffers[i].address != MAP_FAILED)
            munmap(camera->buffers[i].address, camera->buffers[i].length);
    }
    free(camera->buffers);
    camera->buffers = NULL;
}

void v4l2_raw10_init(V4l2Raw10Camera *camera)
{
    if (!camera) return;
    memset(camera, 0, sizeof(*camera));
    camera->fd = -1;
    camera->current_index = -1;
}

void v4l2_raw10_close(V4l2Raw10Camera *camera)
{
    if (!camera) return;
    if (camera->fd >= 0) {
        if (camera->current_index >= 0) {
            struct v4l2_plane plane[VIDEO_MAX_PLANES];
            struct v4l2_buffer buffer;
            memset(plane, 0, sizeof(plane));
            memset(&buffer, 0, sizeof(buffer));
            buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            buffer.memory = V4L2_MEMORY_MMAP;
            buffer.index = (uint32_t)camera->current_index;
            buffer.m.planes = plane;
            buffer.length = VIDEO_MAX_PLANES;
            (void)xioctl(camera->fd, VIDIOC_QBUF, &buffer);
            camera->current_index = -1;
        }
        if (camera->streaming) {
            enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            (void)xioctl(camera->fd, VIDIOC_STREAMOFF, &type);
        }
    }
    unmap_buffers(camera);
    if (camera->fd >= 0) close(camera->fd);
    v4l2_raw10_init(camera);
}

int v4l2_raw10_open(V4l2Raw10Camera *camera,
                    const V4l2Raw10Config *config)
{
    struct v4l2_capability capability;
    struct v4l2_format format;
    struct v4l2_requestbuffers request;
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

    if (!camera || !config || !config->device || !config->width ||
        !config->height)
        return -1;
    v4l2_raw10_init(camera);

    camera->fd = open(config->device, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (camera->fd < 0) return -1;

    memset(&capability, 0, sizeof(capability));
    if (xioctl(camera->fd, VIDIOC_QUERYCAP, &capability) < 0 ||
        !(capability.capabilities & V4L2_CAP_STREAMING) ||
        !(capability.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE))
        goto fail;

    memset(&format, 0, sizeof(format));
    format.type = type;
    format.fmt.pix_mp.width = config->width;
    format.fmt.pix_mp.height = config->height;
    format.fmt.pix_mp.pixelformat = config->pixel_format ?
                                    config->pixel_format : V4L2_PIX_FMT_SRGGB10;
    format.fmt.pix_mp.field = V4L2_FIELD_NONE;
    if (xioctl(camera->fd, VIDIOC_S_FMT, &format) < 0 ||
        xioctl(camera->fd, VIDIOC_G_FMT, &format) < 0 ||
        format.fmt.pix_mp.num_planes < 1)
        goto fail;

    camera->width = format.fmt.pix_mp.width;
    camera->height = format.fmt.pix_mp.height;
    camera->stride = format.fmt.pix_mp.plane_fmt[0].bytesperline;
    camera->pixel_format = format.fmt.pix_mp.pixelformat;
    if (!camera->stride || !format.fmt.pix_mp.plane_fmt[0].sizeimage)
        goto fail;

    memset(&request, 0, sizeof(request));
    request.count = config->buffer_count >= 2 ? config->buffer_count : 2;
    request.type = type;
    request.memory = V4L2_MEMORY_MMAP;
    if (xioctl(camera->fd, VIDIOC_REQBUFS, &request) < 0 || request.count < 2)
        goto fail;
    camera->buffer_count = request.count;
    camera->buffers = calloc(camera->buffer_count, sizeof(*camera->buffers));
    if (!camera->buffers) goto fail;

    for (uint32_t i = 0; i < camera->buffer_count; ++i) {
        struct v4l2_plane plane[VIDEO_MAX_PLANES];
        struct v4l2_buffer buffer;
        memset(plane, 0, sizeof(plane));
        memset(&buffer, 0, sizeof(buffer));
        buffer.type = type;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = i;
        buffer.m.planes = plane;
        buffer.length = VIDEO_MAX_PLANES;
        if (xioctl(camera->fd, VIDIOC_QUERYBUF, &buffer) < 0 ||
            buffer.length < 1 || !plane[0].length)
            goto fail;
        camera->buffers[i].length = plane[0].length;
        camera->buffers[i].address = mmap(NULL, plane[0].length,
                                          PROT_READ | PROT_WRITE, MAP_SHARED,
                                          camera->fd, plane[0].m.mem_offset);
        if (camera->buffers[i].address == MAP_FAILED) goto fail;
        memset(plane, 0, sizeof(plane));
        memset(&buffer, 0, sizeof(buffer));
        buffer.type = type;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = i;
        buffer.m.planes = plane;
        buffer.length = VIDEO_MAX_PLANES;
        if (xioctl(camera->fd, VIDIOC_QBUF, &buffer) < 0) goto fail;
    }

    if (xioctl(camera->fd, VIDIOC_STREAMON, &type) < 0) goto fail;
    camera->streaming = 1;
    return 0;

fail:
    v4l2_raw10_close(camera);
    return -1;
}

int v4l2_raw10_read(void *context, CameraFrame *frame)
{
    V4l2Raw10Camera *camera = context;
    struct v4l2_plane plane[VIDEO_MAX_PLANES];
    struct v4l2_buffer buffer;

    if (!camera || !frame || camera->fd < 0 || !camera->streaming)
        return -1;
    memset(frame, 0, sizeof(*frame));

    if (camera->current_index >= 0) {
        memset(plane, 0, sizeof(plane));
        memset(&buffer, 0, sizeof(buffer));
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = (uint32_t)camera->current_index;
        buffer.m.planes = plane;
        buffer.length = VIDEO_MAX_PLANES;
        if (xioctl(camera->fd, VIDIOC_QBUF, &buffer) < 0) return -1;
        camera->current_index = -1;
    }

    memset(plane, 0, sizeof(plane));
    memset(&buffer, 0, sizeof(buffer));
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.m.planes = plane;
    buffer.length = VIDEO_MAX_PLANES;
    if (xioctl(camera->fd, VIDIOC_DQBUF, &buffer) < 0)
        return errno == EAGAIN ? -EAGAIN : -1;
    if (buffer.index >= camera->buffer_count ||
        plane[0].bytesused > camera->buffers[buffer.index].length)
        return -1;

    camera->current_index = (int)buffer.index;
    frame->timestamp_us = monotonic_us();
    frame->data = camera->buffers[buffer.index].address;
    frame->bytes = plane[0].bytesused;
    frame->width = camera->width;
    frame->height = camera->height;
    frame->stride = camera->stride;
    frame->format = camera->pixel_format;
    frame->valid = 1;
    frame->source = VISION_SOURCE_LIVE;
    return 0;
}
