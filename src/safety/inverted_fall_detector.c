#include "inverted_fall_detector.h"

#include <math.h>
#include <string.h>

static int config_valid(const InvertedFallConfig *config)
{
    return config && isfinite(config->tilt_threshold_deg) &&
           config->tilt_threshold_deg > 90.0f &&
           config->tilt_threshold_deg <= 180.0f &&
           config->confirm_duration_us > 0;
}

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
                        InvertedFallOutput *output)
{
    memset(output, 0, sizeof(*output));
    output->state = detector->state;
    output->total_tilt_deg = tilt_deg;
    output->candidate_since_us = detector->candidate_since_us;
    output->request_disarm =
        detector->state == INVERTED_FALL_CONFIRMED;
}

void inverted_fall_detector_init(InvertedFallDetector *detector)
{
    if (!detector) return;
    memset(detector, 0, sizeof(*detector));
    detector->state = INVERTED_FALL_AIRBORNE_RECOVERABLE;
}

int inverted_fall_detector_step(InvertedFallDetector *detector,
                                const InvertedFallConfig *config,
                                const InvertedFallInput *input,
                                uint64_t now_us,
                                InvertedFallOutput *output)
{
    if (!detector || !config_valid(config) || !input || !output)
        return -1;

    if (detector->state == INVERTED_FALL_CONFIRMED) {
        fill_output(detector, 0.0f, output);
        return 0;
    }

    if (!input->flight_active) {
        detector->state = INVERTED_FALL_AIRBORNE_RECOVERABLE;
        detector->candidate_since_us = 0;
        fill_output(detector, 0.0f, output);
        return 0;
    }

    if (!input->attitude_valid || !isfinite(input->roll_deg) ||
        !isfinite(input->pitch_deg)) {
        /* Invalid or interrupted attitude data cannot prove continuous tilt. */
        detector->state = INVERTED_FALL_AIRBORNE_RECOVERABLE;
        detector->candidate_since_us = 0;
        fill_output(detector, 0.0f, output);
        return 0;
    }

    const float tilt_deg = total_tilt_deg(input->roll_deg, input->pitch_deg);
    if (tilt_deg <= config->tilt_threshold_deg) {
        detector->state = INVERTED_FALL_AIRBORNE_RECOVERABLE;
        detector->candidate_since_us = 0;
        fill_output(detector, tilt_deg, output);
        return 0;
    }

    if (detector->state != INVERTED_FALL_CANDIDATE ||
        now_us < detector->candidate_since_us) {
        detector->state = INVERTED_FALL_CANDIDATE;
        detector->candidate_since_us = now_us;
    } else if (now_us - detector->candidate_since_us >=
               config->confirm_duration_us) {
        detector->state = INVERTED_FALL_CONFIRMED;
    }

    fill_output(detector, tilt_deg, output);
    return 0;
}
