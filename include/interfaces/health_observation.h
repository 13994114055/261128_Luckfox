#ifndef LUCKFOX_HEALTH_OBSERVATION_H
#define LUCKFOX_HEALTH_OBSERVATION_H

#include <stdint.h>

#include "flight_interfaces.h"

/* Source state is descriptive, not an ordered safety severity. */
typedef enum {
    HEALTH_SOURCE_UNKNOWN = 0,
    HEALTH_SOURCE_FRESH,
    HEALTH_SOURCE_STALE,
    HEALTH_SOURCE_INVALID,
} HealthSourceState;

typedef struct {
    HealthSourceState state;
    uint64_t age_us;
    /* Raw provider quality. The health layer records it but does not decide
     * the task-specific threshold here. */
    uint8_t quality;
    uint8_t quality_valid;
} HealthSourceObservation;

/* Health is reported per source so one unavailable sensor does not imply
 * that the whole aircraft is unhealthy. Raw measurements stay in
 * SensorSnapshot. */
typedef struct {
    uint64_t timestamp_us;
    HealthSourceObservation camera;
    HealthSourceObservation flow;
    HealthSourceObservation range;
    HealthSourceObservation attitude;
    HealthSourceObservation gyro;
    HealthSourceObservation accel;
    HealthSourceObservation msp;
} HealthObservation;

/* `observed` means the provider has attempted/published at least one sample.
 * A source with no first sample uses observed=0 and is UNKNOWN. A provider
 * that explicitly reports an unusable sample uses observed=1, valid=0. */
typedef struct {
    uint64_t timestamp_us;
    uint8_t observed;
    uint8_t valid;
    uint8_t quality;
    uint8_t quality_valid;
} HealthSourceInput;

typedef struct {
    uint64_t max_age_us;
} HealthSourcePolicy;

typedef struct {
    HealthSourcePolicy camera;
    HealthSourcePolicy flow;
    HealthSourcePolicy range;
    HealthSourcePolicy attitude;
    HealthSourcePolicy gyro;
    HealthSourcePolicy accel;
    HealthSourcePolicy msp;
} HealthObservationPolicy;

/* MSP is deliberately supplied separately: SensorSnapshot contains decoded
 * FC measurements, but no transport/link health bit.  A caller must report
 * that fact explicitly instead of allowing this layer to infer it. */
typedef struct {
    const SensorSnapshot *snapshot;
    const HealthSourceInput *msp;
} HealthObservationInput;

/* Classify one source sample. A zero max_age_us or future timestamp is an
 * invalid input and returns -1. `age_us` is zero for UNKNOWN/INVALID. */
int health_source_observe(const HealthSourceInput *input,
                          const HealthSourcePolicy *policy,
                          uint64_t now_us,
                          HealthSourceObservation *observation);

/* Convert one sensor snapshot into independent source observations. This is
 * descriptive only: it does not assign an aircraft safety level or emit a
 * control/recovery command. */
int health_observation_from_snapshot(const HealthObservationInput *input,
                                     const HealthObservationPolicy *policy,
                                     uint64_t now_us,
                                     HealthObservation *observation);

#endif
