#ifndef LUCKFOX_INVERTED_FALL_DETECTOR_H
#define LUCKFOX_INVERTED_FALL_DETECTOR_H

#include <stdint.h>

typedef enum {
    INVERTED_FALL_AIRBORNE_RECOVERABLE = 0,
    INVERTED_FALL_CANDIDATE,
    INVERTED_FALL_CONFIRMED,
} InvertedFallState;

typedef struct {
    /* Must be greater than 90 degrees. This is the body thrust-axis tilt
     * relative to world-up, computed from roll and pitch together. */
    float tilt_threshold_deg;
    /* Continuous time above the tilt threshold before disarm is requested. */
    uint64_t confirm_duration_us;
} InvertedFallConfig;

typedef struct {
    float roll_deg;
    float pitch_deg;
    uint8_t attitude_valid;
    /* Caller should set this only while motors are armed/in flight. */
    uint8_t flight_active;
} InvertedFallInput;

typedef struct {
    InvertedFallState state;
    float total_tilt_deg;
    uint64_t candidate_since_us;
    uint8_t request_disarm;
} InvertedFallOutput;

typedef struct {
    InvertedFallState state;
    uint64_t candidate_since_us;
} InvertedFallDetector;

void inverted_fall_detector_init(InvertedFallDetector *detector);

/* Pure state update. A confirmed event stays latched until reinitialized. */
int inverted_fall_detector_step(InvertedFallDetector *detector,
                                const InvertedFallConfig *config,
                                const InvertedFallInput *input,
                                uint64_t now_us,
                                InvertedFallOutput *output);

#endif
