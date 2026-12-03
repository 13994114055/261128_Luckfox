#include "health_observation.h"

#include <string.h>

static HealthSourceInput camera_input(const SensorSnapshot *snapshot)
{
    HealthSourceInput input = {0};
    input.timestamp_us = snapshot->camera.timestamp_us;
    input.observed = (uint8_t)(snapshot->camera.timestamp_us != 0 ||
                               snapshot->camera.valid != 0);
    input.valid = snapshot->camera.valid;
    input.quality_valid = 0;
    return input;
}

static HealthSourceInput flow_input(const SensorSnapshot *snapshot,
                                    uint8_t valid)
{
    HealthSourceInput input = {0};
    input.timestamp_us = snapshot->flow.timestamp_us;
    input.observed = (uint8_t)(snapshot->flow.timestamp_us != 0 || valid != 0);
    input.valid = valid;
    return input;
}

static HealthSourceInput range_input(const SensorSnapshot *snapshot)
{
    HealthSourceInput input = {0};
    input.timestamp_us = snapshot->flow.range_timestamp_us;
    input.observed = (uint8_t)(input.timestamp_us != 0 ||
                               snapshot->flow.range_valid != 0);
    input.valid = snapshot->flow.range_valid;
    return input;
}

static HealthSourceInput flight_input(uint64_t timestamp_us, uint8_t valid)
{
    HealthSourceInput input = {0};
    input.timestamp_us = timestamp_us;
    input.observed = (uint8_t)(timestamp_us != 0 || valid != 0);
    input.valid = valid;
    return input;
}

int health_source_observe(const HealthSourceInput *input,
                          const HealthSourcePolicy *policy,
                          uint64_t now_us,
                          HealthSourceObservation *observation)
{
    if (!input || !policy || !observation || policy->max_age_us == 0)
        return -1;

    memset(observation, 0, sizeof(*observation));
    observation->state = HEALTH_SOURCE_UNKNOWN;
    observation->quality = input->quality;
    observation->quality_valid = input->quality_valid;

    if (!input->observed) return 0;
    if (!input->valid) {
        observation->state = HEALTH_SOURCE_INVALID;
        return 0;
    }
    if (input->timestamp_us == 0 || input->timestamp_us > now_us)
        return -1;

    observation->age_us = now_us - input->timestamp_us;
    observation->state = observation->age_us <= policy->max_age_us ?
                         HEALTH_SOURCE_FRESH : HEALTH_SOURCE_STALE;
    return 0;
}

int health_observation_from_snapshot(const HealthObservationInput *input,
                                     const HealthObservationPolicy *policy,
                                     uint64_t now_us,
                                     HealthObservation *observation)
{
    if (!input || !input->snapshot || !policy || !observation || now_us == 0)
        return -1;

    const SensorSnapshot *snapshot = input->snapshot;
    HealthSourceInput camera = camera_input(snapshot);
    HealthSourceInput flow = flow_input(snapshot, snapshot->flow.flow_valid);
    HealthSourceInput range = range_input(snapshot);
    flow.quality = snapshot->flow.flow_quality;
    flow.quality_valid = (uint8_t)(snapshot->flow.timestamp_us != 0);
    range.quality = snapshot->flow.range_quality;
    range.quality_valid = (uint8_t)(snapshot->flow.range_timestamp_us != 0);
    HealthSourceInput attitude = flight_input(
        snapshot->flight.attitude_timestamp_us,
        snapshot->flight.attitude_valid);
    HealthSourceInput gyro = flight_input(snapshot->flight.gyro_timestamp_us,
                                          snapshot->flight.gyro_valid);
    HealthSourceInput accel = flight_input(snapshot->flight.accel_timestamp_us,
                                           snapshot->flight.accel_valid);
    HealthSourceInput msp = {0};
    if (input->msp) msp = *input->msp;

    memset(observation, 0, sizeof(*observation));
    observation->timestamp_us = now_us;

    if (health_source_observe(&camera, &policy->camera, now_us,
                              &observation->camera) != 0 ||
        health_source_observe(&flow, &policy->flow, now_us,
                              &observation->flow) != 0 ||
        health_source_observe(&range, &policy->range, now_us,
                              &observation->range) != 0 ||
        health_source_observe(&attitude, &policy->attitude, now_us,
                              &observation->attitude) != 0 ||
        health_source_observe(&gyro, &policy->gyro, now_us,
                              &observation->gyro) != 0 ||
        health_source_observe(&accel, &policy->accel, now_us,
                              &observation->accel) != 0 ||
        health_source_observe(&msp, &policy->msp, now_us,
                              &observation->msp) != 0) {
        memset(observation, 0, sizeof(*observation));
        return -1;
    }
    return 0;
}
