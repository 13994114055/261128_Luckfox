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
    /* One-shot event reported by a high-rate detector or FC-side latch. */
    ImpactSource pending_impact_source;
    uint8_t landing_requested;
    /* Trusted FlightApp per-tick hint, NOT a task-issued permission. Only a
     * bounded once-only launch may wait for initial Z/XY while protected.
     * Runtime still validates IDLE/no-control/no-fault entry-wait output. */
    uint8_t takeoff_entry_window;
    /* Trusted, per-tick application retry with fresh actual Z/XY control.
     * Retains landing intent; impact/attitude still take precedence. */
    uint8_t landing_retry_window;
} SafetyRuntime;

int safety_runtime_init(SafetyRuntime *runtime,
                        const SafetyRuntimeConfig *config);
void safety_runtime_set_msp_health(SafetyRuntime *runtime,
                                   const HealthSourceInput *msp_health);
void safety_runtime_set_aircraft_state(SafetyRuntime *runtime,
                                       uint8_t airborne,
                                       uint8_t position_hold_available);

/* Report an already-detected impact for the next safety tick.  This is an
 * input boundary, not the detector itself; the event is consumed once by
 * safety_runtime_apply(). */
int safety_runtime_report_impact(SafetyRuntime *runtime,
                                 ImpactSource source);

/* Persistent intent only. Actual landing control still needs an admitted
 * controller; requesting landing cannot manufacture a valid control. */
void safety_runtime_request_landing(SafetyRuntime *runtime);

/* FlightRuntime-compatible callback: derive source and posture health from
 * this tick's snapshot, classify it, and apply recovery overrides. */
int safety_runtime_apply(void *context,
                         const SensorSnapshot *snapshot,
                         uint64_t now_us,
                         MissionStepOutput *task_output);

#endif
