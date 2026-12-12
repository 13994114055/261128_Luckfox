#ifndef LUCKFOX_AIRBORNE_DETECTOR_H
#define LUCKFOX_AIRBORNE_DETECTOR_H

#include <stdint.h>

typedef enum {
    AIRBORNE_GROUND = 0,
    AIRBORNE_CANDIDATE,
    AIRBORNE_CONFIRMED,
} AirborneState;

typedef struct {
    /* Same sensor-to-surface distance coordinate as range_mm, including any
     * explicitly configured sensor offset; NOT height above takeoff pose. */
    int32_t range_threshold_mm;
    /* Require this many distinct usable range packets above the threshold. */
    uint16_t confirm_sample_count;
    /* Larger gaps between distinct range packets restart the candidate. */
    uint64_t max_sample_gap_us;
} AirborneConfig;

typedef struct {
    int32_t range_mm;
    uint64_t range_timestamp_us;
    /* Caller asserts that the range sample is fresh, valid, and good quality. */
    uint8_t range_usable;
} AirborneInput;

typedef struct {
    AirborneState state;
    uint64_t candidate_since_us;
    uint16_t candidate_sample_count;
    uint8_t airborne;
} AirborneOutput;

typedef struct {
    AirborneState state;
    uint64_t candidate_since_us;
    uint64_t last_range_timestamp_us;
    uint16_t candidate_sample_count;
} AirborneDetector;

void airborne_detector_init(AirborneDetector *detector);

/* Range loss or a short low reading cancels a pending candidate. Once
 * confirmed, airborne stays latched until the detector is explicitly reset. */
int airborne_detector_step(AirborneDetector *detector,
                           const AirborneConfig *config,
                           const AirborneInput *input,
                           uint64_t now_us,
                           AirborneOutput *output);

#endif
