#ifndef LUCKFOX_SAFETY_SUPERVISOR_H
#define LUCKFOX_SAFETY_SUPERVISOR_H

#include <stdint.h>

#include "health_observation.h"
#include "attitude_health.h"
#include "mission_task.h"

/* These are aircraft-level decisions, not individual sensor states. */
typedef enum {
    SAFETY_LEVEL_NORMAL = 0,
    SAFETY_LEVEL_TASK_WAIT,
    SAFETY_LEVEL_AIRBORNE_HOLD,
    SAFETY_LEVEL_ATTITUDE_RECOVERY,
    SAFETY_LEVEL_EMERGENCY,
} SafetyLevel;

typedef enum {
    SAFETY_EVIDENCE_NONE = 0,
    SAFETY_EVIDENCE_CAMERA_STALE = 1u << 0,
    SAFETY_EVIDENCE_FLOW_LOW_QUALITY = 1u << 1,
    SAFETY_EVIDENCE_FLOW_SILENT = 1u << 2,
    SAFETY_EVIDENCE_ATTITUDE_UNSTABLE = 1u << 3,
    SAFETY_EVIDENCE_GYRO_UNAVAILABLE = 1u << 4,
    SAFETY_EVIDENCE_MSP_UNAVAILABLE = 1u << 5,
    SAFETY_EVIDENCE_IMPACT = 1u << 6,
    SAFETY_EVIDENCE_LOW_BATTERY = 1u << 7,
    SAFETY_EVIDENCE_RANGE_LOW_QUALITY = 1u << 8,
    SAFETY_EVIDENCE_RANGE_SILENT = 1u << 9,
} SafetyEvidence;

typedef struct {
    const HealthObservation *health;
    const MissionFallbackPolicy *fallback_policy;
    uint32_t evidence;
    uint8_t airborne;
    uint8_t committed_segment;
    uint8_t impact_detected;
    ImpactSource impact_source;
    uint8_t flow_available;
    uint8_t attitude_stable;
    const AttitudeHealthInput *attitude;
    const AttitudeHealthPolicy *attitude_policy;
    uint8_t position_hold_available;
    /* Ordinary airborne task failure/explicit application request. This is
     * a landing intent, never an instruction to disarm. */
    uint8_t request_landing;
    /* Explicit, validated no-control preflight entry wait. Expected missing
     * flow must not start a sticky IN-FLIGHT reacquisition state. Health and
     * impact/attitude/landing precedence remain unchanged. */
    uint8_t waiting_for_position_entry;
    /* Application-validated bounded launch entry wait; suppresses expected
     * missing flow only, never impact/posture/landing or prior recovery. */
    uint8_t takeoff_entry_window;
    uint8_t landing_retry_window;
    /* Task-declared intentional yaw maneuver rate (dps, >=0). Widens ONLY
     * the yaw-axis attitude-stability rate limit to this value; roll/pitch
     * and angles keep policy limits. Zero means no commanded maneuver. */
    float yaw_rate_expected_dps;
} SafetySupervisorInput;

typedef struct {
    uint8_t flow_quality_min;
    uint8_t range_quality_min;
} SafetyEvidencePolicy;

typedef struct {
    SafetyLevel level;
    uint32_t evidence;
    uint8_t attitude_stable;
    uint8_t pause_task;
    uint8_t request_sensor_reacquire;
    /* A hard data silence may request reopening the host UART descriptor.
     * This does not power-cycle or reset the sensor module. */
    uint8_t request_flow_serial_reopen;
    uint8_t request_attitude_recovery;
    uint8_t request_position_hold;
    uint8_t request_landing;
    ImpactSource impact_source;
} SafetyDecision;

/* Initialize every decision field to a known NORMAL/empty value. */
void safety_decision_reset(SafetyDecision *decision);

/* Convert source observations into evidence bits. This function does not
 * infer attitude instability or impact; those come from dedicated detectors. */
int safety_evidence_from_health(const HealthObservation *health,
                               const SafetyEvidencePolicy *policy,
                               uint32_t *evidence);

/* Apply only the currently agreed precedence rules. Timing, quality
 * thresholds, battery policy and actual recovery commands remain outside
 * this pure classifier. */
int safety_supervisor_classify(const SafetySupervisorInput *input,
                               SafetyDecision *decision);

#endif
