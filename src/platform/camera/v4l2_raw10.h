#ifndef LUCKFOX_V4L2_RAW10_H
#define LUCKFOX_V4L2_RAW10_H

#include <stdint.h>

#include "flight_interfaces.h"

typedef struct {
    const char *device;
    uint32_t width;
    uint32_t height;
    uint32_t pixel_format;
    uint32_t buffer_count;
} V4l2Raw10Config;

typedef struct {
    void *address;
    size_t length;
} V4l2Raw10Buffer;

typedef struct {
    int fd;
    V4l2Raw10Buffer *buffers;
    uint32_t buffer_count;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t pixel_format;
    int current_index;
    int streaming;
} V4l2Raw10Camera;

void v4l2_raw10_init(V4l2Raw10Camera *camera);

/* Open/configure a V4L2 multi-planar RAW10 stream and start capture. */
int v4l2_raw10_open(V4l2Raw10Camera *camera,
                    const V4l2Raw10Config *config);

/* Callback compatible with sensor_camera_read_fn. The returned buffer stays
 * valid until the next call or v4l2_raw10_close(). */
int v4l2_raw10_read(void *context, CameraFrame *frame);

void v4l2_raw10_close(V4l2Raw10Camera *camera);

#endif
