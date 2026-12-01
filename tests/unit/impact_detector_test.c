#include "impact_detector.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    const ImpactDetectorConfig config = {
        .baseline_alpha = 0.1f,
        .threshold_lsb = 20.0f,
        .threshold_ratio = 0.2f,
        .warmup_samples = 2,
        .cooldown_us = 100000,
    };
    const int16_t quiet[3] = {0, 0, 100};
    const int16_t small[3] = {0, 0, 110};
    const int16_t hit[3] = {0, 0, 160};
    const int16_t second_hit[3] = {0, 0, 220};
    ImpactDetector detector;
    ImpactDetectorOutput output;

    impact_detector_init(&detector);
    assert(impact_detector_step(&detector, &config, quiet, 1000, &output) == 0);
    assert(output.valid && !output.impact);
    assert(impact_detector_step(&detector, &config, small, 2000, &output) == 0);
    assert(!output.impact);
    assert(impact_detector_step(&detector, &config, hit, 3000, &output) == 0);
    assert(output.impact && output.delta_lsb > 20.0f);

    /* The cooldown suppresses an immediate second event. */
    assert(impact_detector_step(&detector, &config, quiet, 4000, &output) == 0);
    assert(!output.impact);

    assert(impact_detector_step(&detector, &config, hit, 104000, &output) == 0);
    assert(!output.impact);
    assert(impact_detector_step(&detector, &config, second_hit, 105000, &output) == 0);
    assert(output.impact);
    puts("impact detector baseline, threshold and cooldown PASS");
    return 0;
}
