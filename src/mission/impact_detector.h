#ifndef LUCKFOX_IMPACT_DETECTOR_H
#define LUCKFOX_IMPACT_DETECTOR_H

#include <stdint.h>

/* Detect a sudden change in the three-axis MSP_RAW_IMU magnitude.
 * All magnitudes stay in the FC's raw LSB space. */
typedef struct {
    float baseline_alpha;       /* 0 < alpha <= 1, normal tracking rate */
    float threshold_lsb;        /* absolute minimum delta */
    float threshold_ratio;      /* delta / baseline minimum */
    uint32_t warmup_samples;    /* no events until this many samples exist */
    uint64_t cooldown_us;       /* one-shot event lockout */
} ImpactDetectorConfig;

typedef struct {
    float baseline_lsb;
    uint32_t sample_count;
    uint64_t last_impact_us;
    uint8_t initialized;
} ImpactDetector;

typedef struct {
    uint8_t valid;
    uint8_t impact;
    float magnitude_lsb;
    float baseline_lsb;
    float delta_lsb;
} ImpactDetectorOutput;

void impact_detector_init(ImpactDetector *detector);

/* Return 0 for a valid sample, -1 for invalid arguments or an unready sample. */
int impact_detector_step(ImpactDetector *detector,
                         const ImpactDetectorConfig *config,
                         const int16_t accel_raw_lsb[3],
                         uint64_t now_us,
                         ImpactDetectorOutput *output);

#endif
