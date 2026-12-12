#ifndef LUCKFOX_INVERTED_FALL_DETECTOR_H
#define LUCKFOX_INVERTED_FALL_DETECTOR_H

#include <stdint.h>

typedef enum {
    INVERTED_FALL_AIRBORNE_RECOVERABLE = 0,
    INVERTED_FALL_CANDIDATE,
    INVERTED_FALL_CONFIRMED,
} InvertedFallState;

/* Fixed user policy: total thrust-axis tilt >90deg continuously for 0.6s.
 * Once stopped, wait 6s before requesting hardware/current-attitude inspection.
 * Neither the delay nor sensor health proves touchdown or hardware integrity. */
#define INVERTED_FALL_CONFIRM_US UINT64_C(600000)
#define INVERTED_FALL_INSPECTION_WAIT_US UINT64_C(6000000)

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
    uint8_t inspection_required;
    uint8_t attitude_usable;
    uint8_t currently_inverted;
} InvertedFallOutput;

typedef struct {
    InvertedFallState state;
    uint64_t candidate_since_us;
    uint64_t stop_sent_us;
    uint8_t stop_sent;
} InvertedFallDetector;

void inverted_fall_detector_init(InvertedFallDetector *detector);

/* Record the first successful HOST submission of the latched stop command.
 * Retries do not restart the 6s wait; this is not FC/rotor-stop feedback. */
void inverted_fall_detector_note_stop_sent(InvertedFallDetector *detector,
                                          uint64_t now_us);

/* Pure state update. A confirmed event stays latched until reinitialized. */
int inverted_fall_detector_step(InvertedFallDetector *detector,
                                const InvertedFallInput *input,
                                uint64_t now_us,
                                InvertedFallOutput *output);

#endif
