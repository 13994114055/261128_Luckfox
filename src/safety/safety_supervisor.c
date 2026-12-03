#include "safety_supervisor.h"

#include <string.h>

static int source_unavailable(const HealthSourceObservation *source)
{
    return source->state == HEALTH_SOURCE_UNKNOWN ||
           source->state == HEALTH_SOURCE_STALE;
}

static int source_invalid_without_quality(const HealthSourceObservation *source)
{
    return source->state == HEALTH_SOURCE_INVALID && !source->quality_valid;
}

int safety_evidence_from_health(const HealthObservation *health,
                               const SafetyEvidencePolicy *policy,
                               uint32_t *evidence)
{
    if (!health || !policy || !evidence) return -1;
    uint32_t result = SAFETY_EVIDENCE_NONE;

    if (source_unavailable(&health->camera) ||
        health->camera.state == HEALTH_SOURCE_INVALID)
        result |= SAFETY_EVIDENCE_CAMERA_STALE;

    if (source_unavailable(&health->flow) ||
        source_invalid_without_quality(&health->flow)) {
        result |= SAFETY_EVIDENCE_FLOW_SILENT;
    } else if (health->flow.quality_valid &&
               health->flow.quality < policy->flow_quality_min) {
        result |= SAFETY_EVIDENCE_FLOW_LOW_QUALITY;
    }

    if (source_unavailable(&health->range) ||
        source_invalid_without_quality(&health->range)) {
        result |= SAFETY_EVIDENCE_RANGE_SILENT;
    } else if (health->range.quality_valid &&
               health->range.quality < policy->range_quality_min) {
        result |= SAFETY_EVIDENCE_RANGE_LOW_QUALITY;
    }

    if (source_unavailable(&health->gyro) ||
        health->gyro.state == HEALTH_SOURCE_INVALID)
        result |= SAFETY_EVIDENCE_GYRO_UNAVAILABLE;
    if (source_unavailable(&health->msp) ||
        health->msp.state == HEALTH_SOURCE_INVALID)
        result |= SAFETY_EVIDENCE_MSP_UNAVAILABLE;

    *evidence = result;
    return 0;
}

void safety_decision_reset(SafetyDecision *decision)
{
    if (!decision) return;
    memset(decision, 0, sizeof(*decision));
    decision->level = SAFETY_LEVEL_NORMAL;
}

int safety_supervisor_classify(const SafetySupervisorInput *input,
                               SafetyDecision *decision)
{
    if (!input || !decision) return -1;
    safety_decision_reset(decision);
    decision->evidence = input->evidence;

    uint8_t attitude_stable = input->attitude_stable;
    if (input->attitude && input->attitude_policy) {
        if (attitude_health_is_stable(input->attitude,
                                      input->attitude_policy,
                                      &attitude_stable) != 0)
            return -1;
        if (!attitude_stable)
            decision->evidence |= SAFETY_EVIDENCE_ATTITUDE_UNSTABLE;
    }
    decision->attitude_stable = attitude_stable;

    /* A detected impact starts the post-impact recovery sequence even when
     * the first attitude sample still looks stable. */
    if ((input->evidence & SAFETY_EVIDENCE_IMPACT) != 0 ||
        input->impact_detected) {
        decision->level = SAFETY_LEVEL_ATTITUDE_RECOVERY;
        decision->pause_task = 1;
        decision->request_attitude_recovery = 1;
        return 0;
    }

    /* Attitude recovery has priority over all remaining task-level
     * degradation. */
    if ((input->evidence & SAFETY_EVIDENCE_ATTITUDE_UNSTABLE) != 0 ||
        !attitude_stable) {
        decision->level = SAFETY_LEVEL_ATTITUDE_RECOVERY;
        decision->pause_task = 1;
        decision->request_attitude_recovery = 1;
        return 0;
    }

    const uint32_t flow_silent = input->evidence & SAFETY_EVIDENCE_FLOW_SILENT;
    const uint32_t flow_low = input->evidence & SAFETY_EVIDENCE_FLOW_LOW_QUALITY;

    if (flow_silent != 0) {
        /* A committed door crossing is not interruptible by a missing flow
         * packet. Reacquisition runs in the background while the trajectory
         * completes. Outside the commit segment, wait before acting. */
        decision->request_sensor_reacquire = 1;
        decision->request_flow_serial_reopen = 1;
        if (!input->committed_segment) {
            decision->level = SAFETY_LEVEL_TASK_WAIT;
            decision->pause_task = 1;
        }
        return 0;
    }

    if (flow_low != 0 && !input->committed_segment) {
        decision->level = SAFETY_LEVEL_TASK_WAIT;
        decision->pause_task = 1;
    }
    return 0;
}
