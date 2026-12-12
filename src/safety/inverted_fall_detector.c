#include "inverted_fall_detector.h"

#include <math.h>
#include <string.h>

static float total_tilt_deg(float roll_deg, float pitch_deg)
{
    const double to_rad = 0.017453292519943295769236907684886;
    double upright_component = cos((double)roll_deg * to_rad) *
                               cos((double)pitch_deg * to_rad);
    if (upright_component > 1.0) upright_component = 1.0;
    if (upright_component < -1.0) upright_component = -1.0;
    return (float)(acos(upright_component) / to_rad);
}

static void fill_output(const InvertedFallDetector *detector,
                        float tilt_deg,
                        int attitude_usable, uint64_t now_us,
                        InvertedFallOutput *output)
{
    memset(output, 0, sizeof(*output));
    output->state = detector->state;
    output->total_tilt_deg = tilt_deg;
    output->candidate_since_us = detector->candidate_since_us;
    output->request_disarm =
        detector->state == INVERTED_FALL_CONFIRMED;
    output->attitude_usable = (uint8_t)attitude_usable;
    output->currently_inverted = (uint8_t)(attitude_usable && tilt_deg > 90.0f);
    output->inspection_required = (uint8_t)(output->request_disarm && detector->stop_sent &&
        now_us >= detector->stop_sent_us &&
        now_us - detector->stop_sent_us >= INVERTED_FALL_INSPECTION_WAIT_US);
}

void inverted_fall_detector_init(InvertedFallDetector *detector)
{
    if (!detector) return;
    memset(detector, 0, sizeof(*detector));
    detector->state = INVERTED_FALL_AIRBORNE_RECOVERABLE;
}

void inverted_fall_detector_note_stop_sent(InvertedFallDetector *detector,
                                          uint64_t now_us)
{
    if (!detector || detector->state != INVERTED_FALL_CONFIRMED ||
        detector->stop_sent) return;
    detector->stop_sent = 1;
    detector->stop_sent_us = now_us;
}

int inverted_fall_detector_step(InvertedFallDetector *detector,
                                const InvertedFallInput *input,
                                uint64_t now_us,
                                InvertedFallOutput *output)
{
    if (!detector || !input || !output)
        return -1;

    const int usable = input->attitude_valid && isfinite(input->roll_deg) &&
                       isfinite(input->pitch_deg);
    if (detector->state == INVERTED_FALL_CONFIRMED) {
        fill_output(detector, usable ? total_tilt_deg(input->roll_deg,
                     input->pitch_deg) : 0.0f, usable, now_us, output);
        return 0;
    }

    if (!input->flight_active) {
        detector->state = INVERTED_FALL_AIRBORNE_RECOVERABLE;
        detector->candidate_since_us = 0;
        fill_output(detector, 0.0f, 0, now_us, output);
        return 0;
    }

    if (!usable) {
        /* Invalid or interrupted attitude data cannot prove continuous tilt. */
        detector->state = INVERTED_FALL_AIRBORNE_RECOVERABLE;
        detector->candidate_since_us = 0;
        fill_output(detector, 0.0f, 0, now_us, output);
        return 0;
    }

    const float tilt_deg = total_tilt_deg(input->roll_deg, input->pitch_deg);
    if (!(tilt_deg > 90.0f)) {
        detector->state = INVERTED_FALL_AIRBORNE_RECOVERABLE;
        detector->candidate_since_us = 0;
        fill_output(detector, tilt_deg, 1, now_us, output);
        return 0;
    }

    if (detector->state != INVERTED_FALL_CANDIDATE ||
        now_us < detector->candidate_since_us) {
        detector->state = INVERTED_FALL_CANDIDATE;
        detector->candidate_since_us = now_us;
    } else if (now_us - detector->candidate_since_us >=
               INVERTED_FALL_CONFIRM_US) {
        detector->state = INVERTED_FALL_CONFIRMED;
    }

    fill_output(detector, tilt_deg, 1, now_us, output);
    return 0;
}
