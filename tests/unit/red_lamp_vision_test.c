#include "red_lamp_vision.h"
#include "flight_runtime.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BASE_US 1000000ULL
#define PIXELS ((size_t)VISION_WIDTH * VISION_HEIGHT)
#define NV12_BYTES (PIXELS * 3 / 2)
#define PADDED_STRIDE (VISION_WIDTH + 16)
#define RAW_STRIDE (VISION_WIDTH * 5 / 4 + 16)
static uint8_t image[NV12_BYTES];
static uint8_t padded[(size_t)PADDED_STRIDE * VISION_HEIGHT * 3 / 2];
static uint8_t raw[(size_t)RAW_STRIDE * VISION_HEIGHT];

/* Synthetic pixels use known NV12 colours and are never labelled LIVE. */
static void fill(int luma)
{
    memset(image, luma, PIXELS);
    memset(image + PIXELS, 128, NV12_BYTES - PIXELS);
}

/* Paint planar luminance and shared 2x2 chroma without interpreting RGB bytes. */
static void rectangle(int x0, int y0, int x1, int y1, int yy, int u, int v)
{
    for (int y = y0; y <= y1; ++y) for (int x = x0; x <= x1; ++x) {
        image[(size_t)y * VISION_WIDTH + x] = (uint8_t)yy;
        size_t uv = PIXELS + (size_t)(y / 2) * VISION_WIDTH + (x & ~1);
        image[uv] = (uint8_t)u;
        image[uv + 1] = (uint8_t)v;
    }
}

/* Full markers contain a bright core and red halo on a dark background. */
static void full_pair(void)
{
    fill(30);
    int cx = VISION_WIDTH / 2, cy = VISION_HEIGHT / 2;
    for (int side = -1; side <= 1; side += 2) {
        int x = cx + side * 25;
        rectangle(x - 5, cy - 17, x + 5, cy + 17, 70, 95, 205);
        rectangle(x - 2, cy - 15, x + 2, cy + 15, 250, 128, 128);
    }
}

/* Two compact red squares lack a lamp axis; a visible board edge supports the
 * separate point-pair channel without granting endpoint/quad geometry. */
static void point_pair(void)
{
    fill(100);
    int cx = VISION_WIDTH / 2, cy = VISION_HEIGHT / 2;
    rectangle(cx - 20, cy - 6, cx + 20, cy + 6, 30, 128, 128);
    rectangle(cx - 10, cy - 2, cx - 7, cy + 1, 89, 84, 246);
    rectangle(cx + 6, cy - 2, cx + 9, cy + 1, 89, 84, 246);
}

/* Describe borrowed image storage with a capture timestamp and explicit source. */
static SensorSnapshot frame(uint64_t capture)
{
    SensorSnapshot s;
    memset(&s, 0, sizeof(s));
    s.camera.timestamp_us = capture;
    s.camera.data = image;
    s.camera.bytes = NV12_BYTES;
    s.camera.width = VISION_WIDTH;
    s.camera.height = VISION_HEIGHT;
    s.camera.stride = VISION_WIDTH;
    s.camera.format = CAMERA_FORMAT_NV12;
    s.camera.valid = 1;
    s.camera.source = VISION_SOURCE_TEST;
    return s;
}

/* Allocate a provider with explicit RAW-layout knowledge for synthetic CIF data. */
static void init(RedLampVision *v, int raw_confirmed)
{
    RedLampVisionConfig c;
    red_lamp_vision_default_config(&c);
    c.cif_raw10_bggr = raw_confirmed;
    assert(red_lamp_vision_init(v, &c) == 0);
}

/* Verify detection, empty-result semantics, centre-only geometry and row padding
 * at the actual compiled resolution rather than silently resizing a frame. */
static void test_detection_modes_and_stride(void)
{
    RedLampVision v; init(&v, 0);
    full_pair();
    SensorSnapshot s = frame(BASE_US);
    assert(red_lamp_vision_update(&v, &s, BASE_US) == 0);
    assert(s.raw_vision.state == VISION_OBSERVATION_READY && s.raw_vision.new_result);
    assert(s.raw_vision.source == VISION_SOURCE_TEST && s.raw_vision.target_detected);
    assert(s.raw_vision.detection.lamp_pair == VISION_LAMP_PAIR && !s.raw_vision.detection.quad_ok);
    assert(fabsf(s.raw_vision.detection.cx - VISION_WIDTH / 2.0f) < 1.0f);
    assert(fabsf(s.raw_vision.detection.cy - VISION_HEIGHT / 2.0f) < 1.0f);
    memset(padded, 255, sizeof(padded));
    for (unsigned row = 0; row < VISION_HEIGHT * 3 / 2; ++row)
        memcpy(padded + (size_t)row * PADDED_STRIDE, image + (size_t)row * VISION_WIDTH, VISION_WIDTH);
    s = frame(BASE_US + 1000);
    s.camera.data = padded;
    s.camera.bytes = sizeof(padded) - 16; /* Last-row padding is not required. */
    s.camera.stride = PADDED_STRIDE;
    assert(red_lamp_vision_update(&v, &s, BASE_US + 1000) == 0 && s.raw_vision.target_detected);
    point_pair(); s = frame(BASE_US + 2000);
    assert(red_lamp_vision_update(&v, &s, BASE_US + 2000) == 0 && s.raw_vision.target_detected);
    assert(s.raw_vision.detection.lamp_pair == VISION_POINT_PAIR);
    assert(!s.raw_vision.detection.quad_ok && s.raw_vision.detection.lamp_length_px == 0);
    for (unsigned i = 0; i < 16; ++i) assert(s.raw_vision.detection.lamp_quads[i] == 0);
    fill(30); s = frame(BASE_US + 3000);
    assert(red_lamp_vision_update(&v, &s, BASE_US + 3000) == 0);
    assert(s.raw_vision.state == VISION_OBSERVATION_READY && s.raw_vision.new_result);
    assert(!s.raw_vision.target_detected && !s.raw_vision.detection.valid);
    red_lamp_vision_close(&v);
}

/* Cached detections never gain new timestamps/evidence; outages, old metadata,
 * out-of-order frames and expiry immediately remove the prior target. */
static void test_time_and_repeated_frames(void)
{
    RedLampVision v; init(&v, 0); full_pair();
    SensorSnapshot s = frame(BASE_US + 1000);
    red_lamp_vision_update(&v, &s, BASE_US + 1000);
    assert(s.raw_vision.target_detected);
    red_lamp_vision_update(&v, &s, BASE_US + 2000);
    assert(!s.raw_vision.new_result && s.raw_vision.capture_us == BASE_US + 1000);
    assert(s.raw_vision.processed_us == BASE_US + 1000);
    s.camera.timestamp_us = BASE_US + 500;
    red_lamp_vision_update(&v, &s, BASE_US + 3000);
    assert(!s.raw_vision.target_detected && s.raw_vision.issue == VISION_ISSUE_OUT_OF_ORDER);
    s.camera.timestamp_us = BASE_US + 1000;
    red_lamp_vision_update(&v, &s, BASE_US + 4000);
    assert(s.raw_vision.issue == VISION_ISSUE_NO_NEW_FRAME);
    s.camera.timestamp_us = BASE_US + 5000;
    red_lamp_vision_update(&v, &s, BASE_US + 5000);
    assert(s.raw_vision.new_result && s.raw_vision.target_detected);
    s.camera.source = VISION_SOURCE_LIVE;
    red_lamp_vision_update(&v, &s, BASE_US + 6000);
    assert(s.raw_vision.state == VISION_OBSERVATION_ERROR && s.raw_vision.issue == VISION_ISSUE_METADATA);
    assert(!s.raw_vision.target_detected);
    s.camera.source = VISION_SOURCE_REPLAY;
    s.camera.timestamp_us = BASE_US + 7000;
    red_lamp_vision_update(&v, &s, BASE_US + 7000);
    assert(s.raw_vision.source == VISION_SOURCE_REPLAY && s.raw_vision.new_result);
    red_lamp_vision_update(&v, &s, BASE_US + 207001);
    assert(s.raw_vision.issue == VISION_ISSUE_STALE_FRAME && !s.raw_vision.target_detected);
    red_lamp_vision_close(&v);
}

/* Bad frame descriptors must not reach conversion or remain ordinary misses. */
static void test_invalid_inputs(void)
{
    const VisionIssue issues[] = {VISION_ISSUE_DIMENSIONS, VISION_ISSUE_BUFFER,
        VISION_ISSUE_BUFFER, VISION_ISSUE_FORMAT, VISION_ISSUE_NO_FRAME,
        VISION_ISSUE_FUTURE_FRAME, VISION_ISSUE_RAW_LAYOUT, VISION_ISSUE_METADATA};
    for (unsigned i = 0; i < sizeof(issues) / sizeof(issues[0]); ++i) {
        RedLampVision v; init(&v, 0); full_pair();
        SensorSnapshot s = frame(BASE_US);
        red_lamp_vision_update(&v, &s, BASE_US);
        assert(s.raw_vision.target_detected);
        s.camera.timestamp_us += 1000;
        if (i == 0) --s.camera.width;
        if (i == 1) --s.camera.bytes;
        if (i == 2) s.camera.stride = VISION_WIDTH - 1;
        if (i == 3) s.camera.format = 0;
        if (i == 4) s.camera.valid = 0;
        if (i == 5) s.camera.timestamp_us += 1000;
        if (i == 6) s.camera.format = CAMERA_FORMAT_RG10;
        if (i == 7) s.camera.source = (VisionSource)99;
        assert(red_lamp_vision_update(&v, &s, BASE_US + 1000) == 0);
        assert(s.raw_vision.issue == issues[i]);
        assert(!s.raw_vision.target_detected && !s.raw_vision.new_result && !s.raw_vision.detection.valid);
        red_lamp_vision_close(&v);
    }
    RedLampVisionConfig c; RedLampVision v;
    red_lamp_vision_default_config(&c);
    c.detector.require_lamps = 0;
    assert(red_lamp_vision_init(&v, &c) == -1);
    red_lamp_vision_default_config(&c); c.detector.lamp_length_m = NAN;
    assert(red_lamp_vision_init(&v, &c) == -1);
    assert(vision_detect_nv12(image, VISION_WIDTH, VISION_HEIGHT, &c.detector, NULL) == -1);
    VisionDetection stale; memset(&stale, 0, sizeof(stale)); stale.valid = 1;
    assert(vision_detect_nv12(image, VISION_WIDTH, VISION_HEIGHT, NULL, &stale) == -1);
    assert(!stale.valid);
}

/* Independent bit packing drives the existing RAW10 converter through the
 * provider, including padding bytes that must not become image pixels. */
static void pack_four(uint8_t *p, const unsigned values[4])
{
    memset(p, 0, 5);
    for (unsigned i = 0; i < 4; ++i) for (unsigned bit = 0; bit < 10; ++bit)
        p[(10 * i + bit) / 8] |= ((values[i] >> bit) & 1u) << ((10 * i + bit) % 8);
}

/* Synthetic BGGR samples use bright red-white markers on a dark board. */
static void test_raw10_pipeline(void)
{
    RedLampVision v; init(&v, 1);
    int cx = VISION_WIDTH / 2, cy = VISION_HEIGHT / 2;
    memset(raw, 255, sizeof(raw));
    for (unsigned y = 0; y < VISION_HEIGHT; y += 2) for (unsigned x = 0; x < VISION_WIDTH; x += 4) {
        unsigned top[4], bottom[4];
        for (unsigned k = 0; k < 2; ++k) {
            int xx = (int)(x + 2 * k), yy = (int)y;
            int in_board = abs(xx - cx) <= 36 && abs(yy - cy) <= 34;
            int halo = (abs(xx - (cx - 25)) <= 5 || abs(xx - (cx + 25)) <= 5) && abs(yy - cy) <= 18;
            int core = (abs(xx - (cx - 25)) <= 2 || abs(xx - (cx + 25)) <= 2) && abs(yy - cy) <= 15;
            unsigned r = 320, g = 320, b = 320;
            if (in_board) r = g = b = 72;
            if (halo) { r = 680; g = b = 84; }
            if (core) r = g = b = 1023;
            top[2 * k] = b; top[2 * k + 1] = g;
            bottom[2 * k] = g; bottom[2 * k + 1] = r;
        }
        pack_four(raw + (size_t)y * RAW_STRIDE + x * 5 / 4, top);
        pack_four(raw + (size_t)(y + 1) * RAW_STRIDE + x * 5 / 4, bottom);
    }
    SensorSnapshot s = frame(BASE_US);
    s.camera.data = raw; s.camera.bytes = sizeof(raw);
    s.camera.stride = RAW_STRIDE; s.camera.format = CAMERA_FORMAT_RG10;
    red_lamp_vision_update(&v, &s, BASE_US);
    assert(s.raw_vision.state == VISION_OBSERVATION_READY && s.raw_vision.target_detected);
    assert(fabsf(s.raw_vision.detection.cx - cx) < 2 && fabsf(s.raw_vision.detection.cy - cy) < 2);
    assert(s.raw_vision.source == VISION_SOURCE_TEST);
    red_lamp_vision_close(&v);
}

/* A shared post-capture clock handles a runtime tick taken before acquisition. */
static uint64_t read_clock(void *context)
{ return *(uint64_t *)context; }

/* Capture time remains the original source timestamp, never the polling clock. */
static void test_post_capture_clock(void)
{
    RedLampVision v; init(&v, 0); full_pair();
    SensorSnapshot s = frame(BASE_US + 10);
    red_lamp_vision_update(&v, &s, BASE_US);
    assert(s.raw_vision.issue == VISION_ISSUE_FUTURE_FRAME);
    uint64_t clock = BASE_US + 20;
    assert(red_lamp_vision_set_clock(&v, read_clock, &clock) == 0);
    red_lamp_vision_update(&v, &s, BASE_US);
    assert(s.raw_vision.target_detected && s.raw_vision.capture_us == BASE_US + 10);
    assert(s.raw_vision.processed_us == clock);
    --clock;
    red_lamp_vision_update(&v, &s, BASE_US);
    assert(s.raw_vision.issue == VISION_ISSUE_CLOCK && !s.raw_vision.target_detected);
    red_lamp_vision_close(&v);
}

typedef struct {
    RedLampVision vision;
    int reads, tasks, sends, fail, bad_frame;
    VisionObservationState expected;
} RuntimeFixture;

/* One shared camera read supplies only sensor facts to the runtime. */
static int read_snapshot(void *context, SensorSnapshot *s, uint64_t now)
{
    RuntimeFixture *f = context;
    ++f->reads; *s = frame(now);
    if (f->bad_frame) s->camera.format = 0;
    return 0;
}

/* Programming errors abort the runtime; ordinary frame errors are status facts. */
static int enrich(void *context, SensorSnapshot *s, uint64_t now)
{
    RuntimeFixture *f = context;
    return f->fail ? -1 : red_lamp_vision_update(&f->vision, s, now);
}

/* The task observes detection, without acquiring camera data or requesting control. */
static int task(void *context, const SensorSnapshot *s, uint64_t now, MissionStepOutput *out)
{
    RuntimeFixture *f = context;
    (void)now;
    ++f->tasks;
    assert(s->raw_vision.state == f->expected);
    assert(s->raw_vision.target_detected == (f->expected == VISION_OBSERVATION_READY));
    out->state = MISSION_STATE_RUNNING;
    return 0;
}

/* This counter is a test sink; physical MSP is not linked into this test. */
static int send_control(void *context, const ControlIntent *control)
{
    RuntimeFixture *f = context;
    (void)control; ++f->sends;
    return 0;
}

/* Vision precedes the selected task, and its failure cannot fall through to a send. */
static void test_runtime_ordering(void)
{
    RuntimeFixture f; memset(&f, 0, sizeof(f)); init(&f.vision, 0); full_pair();
    f.expected = VISION_OBSERVATION_READY;
    FlightRuntime r; memset(&r, 0, sizeof(r));
    r.sensor_context = r.control_context = &f;
    r.read_snapshot = read_snapshot; r.send_control = send_control;
    r.task.context = &f; r.task.name = "visual_observer"; r.task.step = task;
    assert(flight_runtime_set_vision_provider(&r, &f, enrich) == 0);
    MissionStepOutput out;
    assert(flight_runtime_step(&r, BASE_US, &out) == 0);
    assert(f.reads == 1 && f.tasks == 1 && !f.sends && !out.control_valid);
    f.bad_frame = 1; f.expected = VISION_OBSERVATION_ERROR;
    assert(flight_runtime_step(&r, BASE_US + 1000, &out) == 0);
    assert(f.reads == 2 && f.tasks == 2 && !f.sends);
    f.fail = 1;
    assert(flight_runtime_step(&r, BASE_US + 2000, &out) == -9);
    assert(f.reads == 3 && f.tasks == 2 && !f.sends);
    red_lamp_vision_close(&f.vision);
}

/* Exercise pixel geometry and all new adapter boundaries without hardware. */
int main(void)
{
    test_detection_modes_and_stride();
    test_time_and_repeated_frames();
    test_invalid_inputs();
    test_raw10_pipeline();
    test_post_capture_clock();
    test_runtime_ordering();
    printf("red lamp provider %dx%d: formats, evidence, freshness and runtime PASS\n", VISION_WIDTH, VISION_HEIGHT);
    return 0;
}
