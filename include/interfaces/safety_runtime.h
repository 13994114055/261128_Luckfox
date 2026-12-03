#ifndef LUCKFOX_SAFETY_RUNTIME_H
#define LUCKFOX_SAFETY_RUNTIME_H

#include "safety_pipeline.h"

typedef struct {
    HealthObservationPolicy health_policy;
    SafetyEvidencePolicy evidence_policy;
    AttitudeHealthPolicy attitude_policy;
    HealthSourceInput msp_health;
    uint8_t position_hold_available;
    uint8_t airborne;
} SafetyRuntimeConfig;

typedef struct {
    SafetyRuntimeConfig config;
    SafetyPipeline pipeline;
    HealthObservation health;
    RecoveryOutput recovery;
} SafetyRuntime;

int safety_runtime_init(SafetyRuntime *runtime,
                        const SafetyRuntimeConfig *config);
void safety_runtime_set_msp_health(SafetyRuntime *runtime,
                                   const HealthSourceInput *msp_health);
void safety_runtime_set_aircraft_state(SafetyRuntime *runtime,
                                       uint8_t airborne,
                                       uint8_t position_hold_available);

/* FlightRuntime-compatible callback: derive source and posture health from
 * this tick's snapshot, classify it, and apply recovery overrides. */
int safety_runtime_apply(void *context,
                         const SensorSnapshot *snapshot,
                         uint64_t now_us,
                         MissionStepOutput *task_output);

#endif
