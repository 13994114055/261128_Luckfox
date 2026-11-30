#include "impact_detector.h"

#include <math.h>
#include <string.h>

static int config_valid(const ImpactDetectorConfig *config)
{
    return config && isfinite(config->baseline_alpha) &&
           config->baseline_alpha > 0.0f && config->baseline_alpha <= 1.0f &&
           isfinite(config->threshold_lsb) && config->threshold_lsb > 0.0f &&
           isfinite(config->threshold_ratio) && config->threshold_ratio >= 0.0f;
}

static float magnitude_lsb(const int16_t accel_raw_lsb[3])
{
    float x = (float)accel_raw_lsb[0];
    float y = (float)accel_raw_lsb[1];
    float z = (float)accel_raw_lsb[2];
    return sqrtf(x * x + y * y + z * z);
}

void impact_detector_init(ImpactDetector *detector)
{
    if (detector) memset(detector, 0, sizeof(*detector));
}

int impact_detector_step(ImpactDetector *detector,
                         const ImpactDetectorConfig *config,
                         const int16_t accel_raw_lsb[3],
                         uint64_t now_us,
                         ImpactDetectorOutput *output)
{
    if (!detector || !config_valid(config) || !accel_raw_lsb || !output)
        return -1;

    memset(output, 0, sizeof(*output));
    output->magnitude_lsb = magnitude_lsb(accel_raw_lsb);
    output->valid = 1;

    if (!detector->initialized) {
        detector->baseline_lsb = output->magnitude_lsb;
        detector->initialized = 1;
    }

    detector->sample_count++;
    output->baseline_lsb = detector->baseline_lsb;
    output->delta_lsb = fabsf(output->magnitude_lsb - detector->baseline_lsb);

    int warm = detector->sample_count < config->warmup_samples;
    int ratio_ready = output->delta_lsb >=
                      detector->baseline_lsb * config->threshold_ratio;
    int absolute_ready = output->delta_lsb >= config->threshold_lsb;
    int cooldown_ready = detector->last_impact_us == 0 ||
                         now_us - detector->last_impact_us >= config->cooldown_us;

    if (!warm && absolute_ready && ratio_ready && cooldown_ready) {
        output->impact = 1;
        detector->last_impact_us = now_us;
        /* Re-lock to the post-event magnitude so one impact is one event. */
        detector->baseline_lsb = output->magnitude_lsb;
    } else if (!absolute_ready || !ratio_ready) {
        detector->baseline_lsb +=
            config->baseline_alpha * (output->magnitude_lsb - detector->baseline_lsb);
    }

    output->baseline_lsb = detector->baseline_lsb;
    return 0;
}
