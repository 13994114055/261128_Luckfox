#ifndef LUCKFOX_RED_LAMP_VISION_H
#define LUCKFOX_RED_LAMP_VISION_H
#include "flight_interfaces.h"
#include "red_lamp/vision.h"

typedef uint64_t (*vision_monotonic_read_fn)(void *context);
typedef struct {
    VisionConfig detector;
    uint64_t max_frame_age_us;
    /* Must be explicitly confirmed for the active camera mode. RG10 alone
     * cannot distinguish CIF DDR packing from other 10-bit/Bayer layouts. */
    uint8_t cif_raw10_bggr;
} RedLampVisionConfig;

typedef struct {
    RedLampVisionConfig config;
    uint8_t *nv12;
    size_t capacity;
    uint64_t last_capture_us, last_now_us;
    uint32_t last_format, last_stride;
    VisionSource last_source;
    VisionObservation cached;
    vision_monotonic_read_fn read_clock;
    void *clock_context;
    uint8_t initialized, have_cached;
} RedLampVision;

/* Source thresholds/geometric ratios are reference defaults, not current
 * airframe calibration. RAW layout confirmation defaults to false. */
void red_lamp_vision_default_config(RedLampVisionConfig *config);
/* Allocate one conversion buffer. Close before reinitializing; calls to the
 * imported detector must be serialized because it has shared work buffers. */
int red_lamp_vision_init(RedLampVision *vision, const RedLampVisionConfig *config);
/* Optional shared monotonic clock, sampled after capture. Without it now_us
 * supplied to update must already be at or after the source frame timestamp. */
int red_lamp_vision_set_clock(RedLampVision *vision, vision_monotonic_read_fn read,
                              void *context);
/* Compatible with flight_vision_update_fn. Ordinary outages return zero with
 * an explicit status; no camera, flight control, association or confidence is invented. */
int red_lamp_vision_update(void *context, SensorSnapshot *snapshot, uint64_t now_us);
/* Release only this provider's owned conversion buffer, never a camera buffer. */
void red_lamp_vision_close(RedLampVision *vision);
#endif
