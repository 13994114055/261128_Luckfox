#include "airborne_detector.h"

#include <string.h>

static int config_valid(const AirborneConfig *config)
{
    return config && config->range_threshold_mm > 0 &&
           config->confirm_sample_count > 0 &&
           config->max_sample_gap_us > 0;
}

static void fill_output(const AirborneDetector *detector,
                        AirborneOutput *output)
{
    memset(output, 0, sizeof(*output));
    output->state = detector->state;
    output->candidate_since_us = detector->candidate_since_us;
    output->candidate_sample_count = detector->candidate_sample_count;
    output->airborne = (uint8_t)(detector->state == AIRBORNE_CONFIRMED);
}

void airborne_detector_init(AirborneDetector *detector)
{
    if (!detector) return;
    memset(detector, 0, sizeof(*detector));
    detector->state = AIRBORNE_GROUND;
}

int airborne_detector_step(AirborneDetector *detector,
                           const AirborneConfig *config,
                           const AirborneInput *input,
                           uint64_t now_us,
                           AirborneOutput *output)
{
    if (!detector || !config_valid(config) || !input || !output) return -1;

    if (detector->state == AIRBORNE_CONFIRMED) {
        fill_output(detector, output);
        return 0;
    }

    if (!input->range_usable || input->range_timestamp_us == 0 ||
        input->range_timestamp_us > now_us ||
        input->range_mm <= config->range_threshold_mm) {
        detector->state = AIRBORNE_GROUND;
        detector->candidate_since_us = 0;
        detector->last_range_timestamp_us = 0;
        detector->candidate_sample_count = 0;
        fill_output(detector, output);
        return 0;
    }

    if (detector->last_range_timestamp_us == input->range_timestamp_us) {
        /* A control-loop tick can observe a cached packet more than once. */
        fill_output(detector, output);
        return 0;
    }
    if (detector->last_range_timestamp_us != 0 &&
        input->range_timestamp_us < detector->last_range_timestamp_us) {
        detector->state = AIRBORNE_GROUND;
        detector->candidate_since_us = 0;
        detector->last_range_timestamp_us = 0;
        detector->candidate_sample_count = 0;
        fill_output(detector, output);
        return 0;
    }
    if (detector->last_range_timestamp_us != 0 &&
        input->range_timestamp_us - detector->last_range_timestamp_us >
            config->max_sample_gap_us) {
        detector->state = AIRBORNE_GROUND;
        detector->candidate_since_us = 0;
        detector->candidate_sample_count = 0;
    }
    detector->last_range_timestamp_us = input->range_timestamp_us;

    if (detector->state != AIRBORNE_CANDIDATE ||
        input->range_timestamp_us < detector->candidate_since_us) {
        detector->state = AIRBORNE_CANDIDATE;
        detector->candidate_since_us = input->range_timestamp_us;
        detector->candidate_sample_count = 1;
    } else if (detector->candidate_sample_count < UINT16_MAX) {
        ++detector->candidate_sample_count;
    }
    if (detector->candidate_sample_count >= config->confirm_sample_count) {
        detector->state = AIRBORNE_CONFIRMED;
    }

    fill_output(detector, output);
    return 0;
}
