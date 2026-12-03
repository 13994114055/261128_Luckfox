#include "health_observation.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    const HealthSourcePolicy policy = {.max_age_us = 10000};
    HealthSourceInput input = {0};
    HealthSourceObservation observation;

    assert(health_source_observe(&input, &policy, 20000, &observation) == 0);
    assert(observation.state == HEALTH_SOURCE_UNKNOWN);
    assert(observation.age_us == 0);

    input.observed = 1;
    input.valid = 0;
    input.timestamp_us = 19000;
    assert(health_source_observe(&input, &policy, 20000, &observation) == 0);
    assert(observation.state == HEALTH_SOURCE_INVALID);

    input.valid = 1;
    input.timestamp_us = 10000;
    assert(health_source_observe(&input, &policy, 20000, &observation) == 0);
    assert(observation.state == HEALTH_SOURCE_FRESH);
    assert(observation.age_us == 10000);

    input.timestamp_us = 9999;
    assert(health_source_observe(&input, &policy, 20000, &observation) == 0);
    assert(observation.state == HEALTH_SOURCE_STALE);
    assert(observation.age_us == 10001);

    input.timestamp_us = 20001;
    assert(health_source_observe(&input, &policy, 20000, &observation) == -1);
    assert(observation.state == HEALTH_SOURCE_UNKNOWN);

    SensorSnapshot snapshot = {0};
    snapshot.camera.timestamp_us = 0;
    snapshot.camera.valid = 0;
    snapshot.flow.timestamp_us = 19950;
    snapshot.flow.range_timestamp_us = 19940;
    snapshot.flow.flow_quality = 12;
    snapshot.flow.range_quality = 88;
    snapshot.flow.flow_valid = 0;
    snapshot.flow.range_valid = 1;
    snapshot.flight.attitude_timestamp_us = 19900;
    snapshot.flight.attitude_valid = 1;
    snapshot.flight.gyro_timestamp_us = 18000;
    snapshot.flight.gyro_valid = 1;
    snapshot.flight.accel_timestamp_us = 19900;
    snapshot.flight.accel_valid = 1;

    const HealthObservationPolicy policies = {
        .camera = {.max_age_us = 1000},
        .flow = {.max_age_us = 1000},
        .range = {.max_age_us = 1000},
        .attitude = {.max_age_us = 1000},
        .gyro = {.max_age_us = 1000},
        .accel = {.max_age_us = 1000},
        .msp = {.max_age_us = 1000},
    };
    HealthObservationInput aggregate_input = {
        .snapshot = &snapshot,
        .msp = NULL,
    };
    HealthObservation aggregate;
    assert(health_observation_from_snapshot(&aggregate_input, &policies,
                                            20000, &aggregate) == 0);
    assert(aggregate.timestamp_us == 20000);
    assert(aggregate.camera.state == HEALTH_SOURCE_UNKNOWN);
    assert(aggregate.flow.state == HEALTH_SOURCE_INVALID);
    assert(aggregate.flow.quality_valid == 1);
    assert(aggregate.flow.quality == 12);
    assert(aggregate.range.state == HEALTH_SOURCE_FRESH);
    assert(aggregate.range.quality_valid == 1);
    assert(aggregate.range.quality == 88);
    assert(aggregate.attitude.state == HEALTH_SOURCE_FRESH);
    assert(aggregate.gyro.state == HEALTH_SOURCE_STALE);
    assert(aggregate.accel.state == HEALTH_SOURCE_FRESH);
    assert(aggregate.msp.state == HEALTH_SOURCE_UNKNOWN);

    HealthSourceInput msp = {
        .timestamp_us = 19990,
        .observed = 1,
        .valid = 0,
    };
    aggregate_input.msp = &msp;
    assert(health_observation_from_snapshot(&aggregate_input, &policies,
                                            20000, &aggregate) == 0);
    assert(aggregate.msp.state == HEALTH_SOURCE_INVALID);

    puts("health observation source and snapshot aggregation PASS");
    return 0;
}
