#include "inverted_fall_detector.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    InvertedFallDetector detector;
    InvertedFallOutput output;
    InvertedFallInput input = {
        .attitude_valid = 1,
        .flight_active = 1,
    };

    inverted_fall_detector_init(&detector);

    /* 70 deg is a recoverable tilt and does not start the candidate timer. */
    input.roll_deg = 70.0f;
    assert(inverted_fall_detector_step(&detector, &input, 1000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_AIRBORNE_RECOVERABLE);
    assert(!output.request_disarm && fabsf(output.total_tilt_deg - 70.0f) < 0.1f);

    /* Total tilt uses both axes, rather than treating roll as the only tilt. */
    input.roll_deg = 70.0f;
    input.pitch_deg = 20.0f;
    assert(inverted_fall_detector_step(&detector, &input, 2000,
                                       &output) == 0);
    assert(output.total_tilt_deg > 70.0f &&
           output.total_tilt_deg < 80.0f);
    assert(output.state == INVERTED_FALL_AIRBORNE_RECOVERABLE);
    assert(!output.request_disarm);

    /* An invalid attitude sample interrupts continuity and resets the timer. */
    input.attitude_valid = 0;
    assert(inverted_fall_detector_step(&detector, &input, 52000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_AIRBORNE_RECOVERABLE);
    assert(!output.request_disarm);

    input.attitude_valid = 1;
    input.roll_deg = 60.0f;
    input.pitch_deg = 0.0f;
    assert(inverted_fall_detector_step(&detector, &input, 60000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_AIRBORNE_RECOVERABLE);
    assert(!output.request_disarm);

    input.roll_deg = 110.0f;
    assert(inverted_fall_detector_step(&detector, &input, 61000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CANDIDATE);
    assert(inverted_fall_detector_step(&detector, &input, 610999,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CANDIDATE);
    assert(!output.request_disarm);
    assert(inverted_fall_detector_step(&detector, &input, 660999,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CANDIDATE);
    assert(!output.request_disarm);
    assert(inverted_fall_detector_step(&detector, &input, 661000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CONFIRMED);
    assert(output.request_disarm);
    assert(!output.inspection_required);
    assert(output.attitude_usable && output.currently_inverted);

    /* No successful stop submission: no inspection timer is assumed. */
    assert(inverted_fall_detector_step(&detector, &input, 8000000,
                                       &output) == 0);
    assert(!output.inspection_required);
    inverted_fall_detector_note_stop_sent(&detector, 8000000);
    inverted_fall_detector_note_stop_sent(&detector, 9000000);
    assert(detector.stop_sent_us == 8000000);
    assert(inverted_fall_detector_step(&detector, &input, 13000000,
                                       &output) == 0);
    assert(!output.inspection_required && output.request_disarm);
    assert(inverted_fall_detector_step(&detector, &input, 14000000,
                                       &output) == 0);
    assert(output.inspection_required && output.request_disarm);
    assert(output.currently_inverted);

    /* Confirmation is latched even if attitude later returns upright. */
    input.roll_deg = 0.0f;
    assert(inverted_fall_detector_step(&detector, &input, 15000000,
                                       &output) == 0);
    assert(output.state == INVERTED_FALL_CONFIRMED);
    assert(output.request_disarm);
    assert(output.inspection_required && output.attitude_usable);
    assert(!output.currently_inverted);
    input.attitude_valid = 0;
    assert(inverted_fall_detector_step(&detector, &input, 16000000,
                                       &output) == 0);
    assert(output.inspection_required && output.request_disarm);
    assert(!output.attitude_usable && !output.currently_inverted);

    puts("inverted fall fixed confirmation, stop latch and 6s inspection request PASS");
    return 0;
}
