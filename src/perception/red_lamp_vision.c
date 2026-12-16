#include "red_lamp_vision.h"
#include "raw10.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Keep source thresholds explicit and disable implicit RAW interpretation.
 * There is no dependency on a neural model or camera extrinsic parameters. */
void red_lamp_vision_default_config(RedLampVisionConfig *c)
{
    if (!c) return;
    memset(c, 0, sizeof(*c));
    vision_default_config(&c->detector);
    c->max_frame_age_us = 200000;
}

/* Validate denominators/ranges before the imported detector's geometry uses
 * them. Production provider mode requires red lamps, not the old dark-board fallback. */
static int config_valid(const RedLampVisionConfig *c)
{
    if (!c || !c->max_frame_age_us) return 0;
    const VisionConfig *d = &c->detector;
    return d->require_lamps == 1 && d->min_area > 0 && d->max_area >= d->min_area &&
        isfinite(d->min_aspect) && d->min_aspect > 0 && isfinite(d->max_aspect) &&
        d->max_aspect >= d->min_aspect && isfinite(d->min_fill) &&
        d->min_fill >= 0 && d->min_fill <= 1 && isfinite(d->min_yellow_ratio) &&
        d->min_yellow_ratio >= 0 && d->min_yellow_ratio <= 1 &&
        isfinite(d->min_contrast) && d->min_contrast >= 0 &&
        isfinite(d->board_width_m) && d->board_width_m > 0 &&
        isfinite(d->board_height_m) && d->board_height_m > 0 &&
        isfinite(d->lamp_length_m) && d->lamp_length_m > 0 &&
        VISION_WIDTH > 0 && VISION_WIDTH % 4 == 0 &&
        VISION_HEIGHT > 0 && VISION_HEIGHT % 2 == 0 &&
        isfinite(VISION_Y_SCALE) && VISION_Y_SCALE > 0;
}

/* Allocate at setup only; shared RAW10 conversion is reused rather than copied
 * from the extraction package. No hardware or threads are started here. */
int red_lamp_vision_init(RedLampVision *v, const RedLampVisionConfig *c)
{
    if (!v || !config_valid(c)) return -1;
    RedLampVisionConfig copy = *c;
    memset(v, 0, sizeof(*v));
    v->config = copy;
    v->capacity = (size_t)VISION_WIDTH * VISION_HEIGHT * 3 / 2;
    v->nv12 = malloc(v->capacity);
    if (!v->nv12) return -1;
    raw10_init();
    v->initialized = 1;
    return 0;
}

/* Sample the application-owned clock after sensor capture; source timestamps
 * remain unchanged even if an older loop-start time was passed to the runtime. */
int red_lamp_vision_set_clock(RedLampVision *v, vision_monotonic_read_fn read, void *context)
{
    if (!v || !v->initialized) return -1;
    v->read_clock = read;
    v->clock_context = context;
    return 0;
}

/* Clear stale detections on every unavailable/error condition. Remember the
 * consumed timestamp, so an old successful frame cannot be reconfirmed later. */
static void unavailable(RedLampVision *v, VisionObservation *out,
                         VisionObservationState state, VisionIssue issue)
{
    v->have_cached = 0;
    memset(&v->cached, 0, sizeof(v->cached));
    memset(out, 0, sizeof(*out));
    out->state = state;
    out->issue = issue;
}

/* Validate the active bytes, including separate padded Y/UV rows, using checked
 * arithmetic before any input pointer is traversed or conversion is invoked. */
static VisionIssue validate_buffer(const CameraFrame *f, const RedLampVisionConfig *c)
{
    size_t minimum;
    if (f->width != VISION_WIDTH || f->height != VISION_HEIGHT) return VISION_ISSUE_DIMENSIONS;
    if (f->source < VISION_SOURCE_UNSPECIFIED || f->source > VISION_SOURCE_REPLAY)
        return VISION_ISSUE_METADATA;
    if (f->format == CAMERA_FORMAT_RG10) {
        if (!c->cif_raw10_bggr) return VISION_ISSUE_RAW_LAYOUT;
        if (f->stride < (size_t)f->width * 5 / 4 || f->stride > SIZE_MAX / f->height)
            return VISION_ISSUE_BUFFER;
        minimum = (size_t)f->stride * f->height;
    } else if (f->format == CAMERA_FORMAT_NV12) {
        size_t rows = (size_t)f->height + f->height / 2 - 1;
        if (f->stride < f->width || f->stride > (SIZE_MAX - f->width) / rows)
            return VISION_ISSUE_BUFFER;
        minimum = (size_t)f->stride * rows + f->width;
    } else return VISION_ISSUE_FORMAT;
    return f->bytes < minimum ? VISION_ISSUE_BUFFER : VISION_ISSUE_NONE;
}

/* Repack NV12 planes row by row or use the shared CIF/BGGR converter. Padding
 * never becomes image pixels, and borrowed camera data is not retained. */
static int make_nv12(RedLampVision *v, const CameraFrame *f)
{
    if (f->format == CAMERA_FORMAT_RG10)
        return raw10_to_nv12(f->data, f->bytes, f->stride, f->width, f->height, v->nv12);
    for (unsigned y = 0; y < f->height; ++y)
        memcpy(v->nv12 + (size_t)y * f->width, f->data + (size_t)y * f->stride, f->width);
    const uint8_t *uv = f->data + (size_t)f->stride * f->height;
    uint8_t *packed_uv = v->nv12 + (size_t)f->width * f->height;
    for (unsigned y = 0; y < f->height / 2; ++y)
        memcpy(packed_uv + (size_t)y * f->width, uv + (size_t)y * f->stride, f->width);
    return 0;
}

/* Process a trustworthy new image once. A fresh duplicate may expose cached
 * facts with new_result=0; invalid input instead clears them immediately. */
int red_lamp_vision_update(void *context, SensorSnapshot *s, uint64_t now_us)
{
    RedLampVision *v = context;
    if (!v || !v->initialized || !s) return -1;
    VisionObservation *out = &s->raw_vision;
    const CameraFrame *f = &s->camera;
    uint64_t now = v->read_clock ? v->read_clock(v->clock_context) : now_us;
    if (!now || (v->last_now_us && now < v->last_now_us)) {
        unavailable(v, out, VISION_OBSERVATION_UNAVAILABLE, VISION_ISSUE_CLOCK);
        return 0;
    }
    v->last_now_us = now;
    if (!f->valid || !f->data || !f->timestamp_us) {
        unavailable(v, out, VISION_OBSERVATION_UNAVAILABLE, VISION_ISSUE_NO_FRAME);
        return 0;
    }
    if (f->timestamp_us > now) {
        unavailable(v, out, VISION_OBSERVATION_UNAVAILABLE, VISION_ISSUE_FUTURE_FRAME);
        return 0;
    }
    if (now - f->timestamp_us > v->config.max_frame_age_us) {
        unavailable(v, out, VISION_OBSERVATION_UNAVAILABLE, VISION_ISSUE_STALE_FRAME);
        return 0;
    }
    VisionIssue issue = validate_buffer(f, &v->config);
    if (issue != VISION_ISSUE_NONE) {
        unavailable(v, out, VISION_OBSERVATION_ERROR, issue);
        return 0;
    }
    if (f->timestamp_us < v->last_capture_us) {
        unavailable(v, out, VISION_OBSERVATION_UNAVAILABLE, VISION_ISSUE_OUT_OF_ORDER);
        return 0;
    }
    if (f->timestamp_us == v->last_capture_us) {
        if (!v->have_cached) {
            unavailable(v, out, VISION_OBSERVATION_UNAVAILABLE, VISION_ISSUE_NO_NEW_FRAME);
        } else if (f->format != v->last_format || f->stride != v->last_stride || f->source != v->last_source) {
            unavailable(v, out, VISION_OBSERVATION_ERROR, VISION_ISSUE_METADATA);
        } else {
            *out = v->cached;
            out->new_result = 0;
        }
        return 0;
    }
    VisionDetection d;
    memset(&d, 0, sizeof(d));
    if (make_nv12(v, f) || vision_detect_nv12(v->nv12, f->width, f->height, &v->config.detector, &d) ||
        (d.valid && (!isfinite(d.cx) || !isfinite(d.cy) || !isfinite(d.score) ||
         d.cx < 0 || d.cx >= f->width || d.cy < 0 || d.cy >= f->height ||
         (d.lamp_pair != VISION_LAMP_PAIR && d.lamp_pair != VISION_POINT_PAIR)))) {
        unavailable(v, out, VISION_OBSERVATION_ERROR, VISION_ISSUE_DETECTOR);
        return 0;
    }
    memset(out, 0, sizeof(*out));
    out->state = VISION_OBSERVATION_READY;
    out->source = f->source;
    out->capture_us = f->timestamp_us;
    out->processed_us = now;
    out->width = f->width;
    out->height = f->height;
    out->new_result = 1;
    out->target_detected = d.valid != 0;
    out->detection = d;
    v->last_capture_us = f->timestamp_us;
    v->last_format = f->format;
    v->last_stride = f->stride;
    v->last_source = f->source;
    v->cached = *out;
    v->have_cached = 1;
    return 0;
}

/* Free only owned storage; the upstream CameraFrame remains the provider's. */
void red_lamp_vision_close(RedLampVision *v)
{
    if (!v) return;
    if (v->initialized) free(v->nv12);
    memset(v, 0, sizeof(*v));
}
