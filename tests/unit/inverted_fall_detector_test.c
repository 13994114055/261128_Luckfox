#include "inverted_fall_detector.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    const InvertedFallConfig config = {
        .tilt_threshold_deg = 120.0f,
        .confirm_duration_us = 600000,
    };
    InvertedFallDetector detector;
    InvertedFallOutput output;
    InvertedFallInput input = {
        .attitude_valid = 1,
        .flight_active = 1,
    };

    /* The threshold itself is rejected by design: it must be above 90 deg. */
    InvertedFallConfig invalid = config;
    invalid.tilt_threshold_deg = 90.0f;
    inverted_fall_detector_init(&detector);
    assert(inverted_fall_detector_step(&detector, &invalid, &input, 0,
                                       &output) == -1);

    /* 70 deg is a recoverable tilt and does not start the candidate timer. */
    input.roll_deg = 70.0f;
    assert(inverted_fall_detector_step(&detector, &config, &input, 1000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_AIRBORNE_RECOVERABLE);
    assert(!output.request_disarm && fabsf(output.total_tilt_deg - 70.0f) < 0.1f);

    /* Total tilt uses both axes, rather than treating roll as the only tilt. */
    input.roll_deg = 70.0f;
    input.pitch_deg = 20.0f;
    assert(inverted_fall_detector_step(&detector, &config, &input, 2000,
                                       &output) == 0);
    assert(output.total_tilt_deg > 70.0f &&
           output.total_tilt_deg < config.tilt_threshold_deg);
    assert(output.state == INVERTED_FALL_AIRBORNE_RECOVERABLE);
    assert(!output.request_disarm);

    /* An invalid attitude sample interrupts continuity and resets the timer. */
    input.attitude_valid = 0;
    assert(inverted_fall_detector_step(&detector, &config, &input, 52000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_AIRBORNE_RECOVERABLE);
    assert(!output.request_disarm);

    input.attitude_valid = 1;
    input.roll_deg = 120.0f;
    input.pitch_deg = 0.0f;
    assert(inverted_fall_detector_step(&detector, &config, &input, 60000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_AIRBORNE_RECOVERABLE);
    assert(!output.request_disarm);

    input.roll_deg = 130.0f;
    assert(inverted_fall_detector_step(&detector, &config, &input, 61000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CANDIDATE);
    assert(inverted_fall_detector_step(&detector, &config, &input, 610999,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CANDIDATE);
    assert(!output.request_disarm);
    assert(inverted_fall_detector_step(&detector, &config, &input, 660999,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CANDIDATE);
    assert(!output.request_disarm);
    assert(inverted_fall_detector_step(&detector, &config, &input, 661000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CONFIRMED);
    assert(output.request_disarm);

    /* Confirmation is latched even if attitude later returns upright. */
    input.roll_deg = 0.0f;
    assert(inverted_fall_detector_step(&detector, &config, &input, 671000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CONFIRMED);
    assert(output.request_disarm);

    puts("inverted fall tilt confirmation and disarm latch PASS");
    return 0;
}
