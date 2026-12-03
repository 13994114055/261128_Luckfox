#include "airborne_detector.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    const AirborneConfig config = {
        .range_threshold_mm = 100,
        .confirm_sample_count = 5,
        .max_sample_gap_us = 40000,
    };
    AirborneDetector detector;
    AirborneOutput output;
    airborne_detector_init(&detector);

    AirborneInput input = {
        .range_mm = 99,
        .range_timestamp_us = 1000,
        .range_usable = 1,
    };
    assert(airborne_detector_step(&detector, &config, &input, 1000,
                                  &output) == 0);
    assert(output.state == AIRBORNE_GROUND && !output.airborne);

    /* A brief range jump is only a candidate and is canceled by a low sample. */
    input.range_mm = 150;
    input.range_timestamp_us = 2000;
    assert(airborne_detector_step(&detector, &config, &input, 2000,
                                  &output) == 0);
    assert(output.state == AIRBORNE_CANDIDATE && !output.airborne);
    input.range_mm = 50;
    input.range_timestamp_us = 20000;
    assert(airborne_detector_step(&detector, &config, &input, 20000,
                                  &output) == 0);
    assert(output.state == AIRBORNE_GROUND && !output.airborne);

    /* Re-reading one cached packet cannot count as another range sample. */
    input.range_mm = 200;
    input.range_timestamp_us = 30000;
    input.range_usable = 1;
    assert(airborne_detector_step(&detector, &config, &input, 30000,
                                  &output) == 0);
    assert(airborne_detector_step(&detector, &config, &input, 79999,
                                  &output) == 0);
    assert(!output.airborne && output.candidate_sample_count == 1);

    /* An unusable sample cancels the candidate. */
    input.range_usable = 0;
    assert(airborne_detector_step(&detector, &config, &input, 80000,
                                  &output) == 0);
    assert(output.state == AIRBORNE_GROUND && !output.airborne);

    input.range_usable = 1;
    input.range_timestamp_us = 90000;
    assert(airborne_detector_step(&detector, &config, &input, 90000,
                                  &output) == 0);
    input.range_timestamp_us = 110000;
    assert(airborne_detector_step(&detector, &config, &input, 110000,
                                  &output) == 0);
    input.range_timestamp_us = 130000;
    assert(airborne_detector_step(&detector, &config, &input, 130000,
                                  &output) == 0);
    input.range_timestamp_us = 140000;
    assert(airborne_detector_step(&detector, &config, &input, 140000,
                                  &output) == 0);
    assert(output.state == AIRBORNE_CANDIDATE &&
           output.candidate_sample_count == 4 && !output.airborne);
    input.range_timestamp_us = 150000;
    assert(airborne_detector_step(&detector, &config, &input, 150000,
                                  &output) == 0);
    assert(output.state == AIRBORNE_CONFIRMED && output.airborne &&
           output.candidate_sample_count == 5);

    /* A robot passing under the aircraft must not clear confirmed airborne. */
    input.range_mm = 50;
    input.range_timestamp_us = 170000;
    assert(airborne_detector_step(&detector, &config, &input, 170000,
                                  &output) == 0);
    assert(output.state == AIRBORNE_CONFIRMED && output.airborne);

    /* One missed 50 Hz packet gives a 40 ms gap and preserves the count. */
    airborne_detector_init(&detector);
    input.range_mm = 200;
    input.range_timestamp_us = 200000;
    assert(airborne_detector_step(&detector, &config, &input, 200000,
                                  &output) == 0);
    input.range_timestamp_us = 220000;
    assert(airborne_detector_step(&detector, &config, &input, 220000,
                                  &output) == 0);
    input.range_timestamp_us = 260000;
    assert(airborne_detector_step(&detector, &config, &input, 260000,
                                  &output) == 0);
    assert(output.candidate_sample_count == 3 && !output.airborne);
    input.range_timestamp_us = 280000;
    assert(airborne_detector_step(&detector, &config, &input, 280000,
                                  &output) == 0);
    input.range_timestamp_us = 300000;
    assert(airborne_detector_step(&detector, &config, &input, 300000,
                                  &output) == 0);
    assert(output.airborne && output.candidate_sample_count == 5);

    /* A gap just beyond policy restarts at the current distinct sample. */
    airborne_detector_init(&detector);
    input.range_timestamp_us = 400000;
    assert(airborne_detector_step(&detector, &config, &input, 400000,
                                  &output) == 0);
    input.range_timestamp_us = 420000;
    assert(airborne_detector_step(&detector, &config, &input, 420000,
                                  &output) == 0);
    input.range_timestamp_us = 460001;
    assert(airborne_detector_step(&detector, &config, &input, 460001,
                                  &output) == 0);
    assert(output.candidate_sample_count == 1 && !output.airborne);
    for (uint64_t timestamp = 480001; timestamp <= 540001;
         timestamp += 20000) {
        input.range_timestamp_us = timestamp;
        assert(airborne_detector_step(&detector, &config, &input, timestamp,
                                      &output) == 0);
    }
    assert(output.airborne && output.candidate_sample_count == 5);

    puts("airborne_detector_test PASS");
    return 0;
}
