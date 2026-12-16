#ifndef LUCKFOX_VISION_OBSERVATION_H
#define LUCKFOX_VISION_OBSERVATION_H
#include <stdint.h>

typedef enum {
    VISION_SOURCE_UNSPECIFIED, VISION_SOURCE_LIVE, VISION_SOURCE_TEST, VISION_SOURCE_REPLAY
} VisionSource;
typedef enum { VISION_OBSERVATION_UNAVAILABLE, VISION_OBSERVATION_READY,
               VISION_OBSERVATION_ERROR } VisionObservationState;
typedef enum {
    VISION_ISSUE_NONE, VISION_ISSUE_NO_FRAME, VISION_ISSUE_STALE_FRAME,
    VISION_ISSUE_FUTURE_FRAME, VISION_ISSUE_OUT_OF_ORDER, VISION_ISSUE_DIMENSIONS,
    VISION_ISSUE_FORMAT, VISION_ISSUE_BUFFER, VISION_ISSUE_RAW_LAYOUT,
    VISION_ISSUE_DETECTOR, VISION_ISSUE_CLOCK, VISION_ISSUE_METADATA, VISION_ISSUE_NO_NEW_FRAME
} VisionIssue;
enum { VISION_NO_LAMPS = 0, VISION_LAMP_PAIR = 1, VISION_POINT_PAIR = 2 };

/* Pixel-domain evidence only. score is an unnormalised detector ranking, not
 * confidence. Lamp boxes/quads and the extrapolated board have distinct meaning. */
typedef struct {
    int valid, quad_ok;
    int x0, y0, x1, y1, area;
    float cx, cy, fill, yellow_ratio, contrast, score;
    int lamp_pair;
    float lamp_length_px, lamp_centers[4];
    int lamp_boxes[8];
    float lamp_quads[16], board_quad[8];
} RedLampDetection;

/* Empty READY is a successful detection with no target. An unavailable/error
 * frame cannot be consumed as target absence. Source time is never refreshed. */
typedef struct {
    VisionObservationState state;
    VisionIssue issue;
    VisionSource source;
    uint64_t capture_us, processed_us;
    uint32_t width, height;
    uint8_t new_result, target_detected;
    RedLampDetection detection;
} VisionObservation;

/* Portable fourcc values; RAW10 packing/Bayer layout still needs explicit
 * provider confirmation, as this code alone does not describe CIF DDR packing. */
#define CAMERA_FORMAT_NV12 0x3231564eu
#define CAMERA_FORMAT_RG10 0x30314752u
#endif
