#include "safety_supervisor.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    SafetyDecision decision = {
        .level = SAFETY_LEVEL_EMERGENCY,
        .evidence = SAFETY_EVIDENCE_IMPACT,
        .pause_task = 1,
        .request_landing = 1,
    };

    safety_decision_reset(&decision);
    assert(decision.level == SAFETY_LEVEL_NORMAL);
    assert(decision.evidence == SAFETY_EVIDENCE_NONE);
    assert(decision.pause_task == 0);
    assert(decision.request_sensor_reacquire == 0);
    assert(decision.request_attitude_recovery == 0);
    assert(decision.request_position_hold == 0);
    assert(decision.request_landing == 0);

    SafetySupervisorInput input = {
        .evidence = SAFETY_EVIDENCE_FLOW_SILENT,
        .committed_segment = 1,
        .attitude_stable = 1,
    };
    assert(safety_supervisor_classify(&input, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_NORMAL);
    assert(decision.pause_task == 0);
    assert(decision.request_sensor_reacquire == 1);

    input.committed_segment = 0;
    assert(safety_supervisor_classify(&input, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_TASK_WAIT);
    assert(decision.pause_task == 1);
    assert(decision.request_sensor_reacquire == 1);

    input.evidence = SAFETY_EVIDENCE_FLOW_LOW_QUALITY;
    input.committed_segment = 1;
    assert(safety_supervisor_classify(&input, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_NORMAL);
    assert(decision.pause_task == 0);
    assert(decision.request_sensor_reacquire == 0);

    input.evidence = SAFETY_EVIDENCE_ATTITUDE_UNSTABLE |
                     SAFETY_EVIDENCE_FLOW_SILENT;
    assert(safety_supervisor_classify(&input, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_ATTITUDE_RECOVERY);
    assert(decision.pause_task == 1);
    assert(decision.request_attitude_recovery == 1);

    input.evidence = SAFETY_EVIDENCE_IMPACT;
    input.attitude_stable = 1;
    input.committed_segment = 1;
    input.impact_source = IMPACT_SOURCE_UNKNOWN_EXTERNAL;
    assert(safety_supervisor_classify(&input, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_ATTITUDE_RECOVERY);
    assert(decision.pause_task == 1);
    assert(decision.request_attitude_recovery == 1);
    assert(decision.impact_source == IMPACT_SOURCE_UNKNOWN_EXTERNAL);

    input.evidence = SAFETY_EVIDENCE_NONE;
    input.impact_detected = 1;
    input.impact_source = IMPACT_SOURCE_NONE;
    assert(safety_supervisor_classify(&input, &decision) == 0);
    assert(decision.impact_source == IMPACT_SOURCE_UNKNOWN_EXTERNAL);

    SafetySupervisorInput waiting = {
        .evidence = SAFETY_EVIDENCE_FLOW_SILENT | SAFETY_EVIDENCE_RANGE_SILENT,
        .attitude_stable = 1, .waiting_for_position_entry = 1,
    };
    assert(safety_supervisor_classify(&waiting, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_NORMAL);
    assert(decision.evidence == waiting.evidence); /* Health was not fabricated. */
    assert(!decision.request_sensor_reacquire && !decision.request_flow_serial_reopen);
    waiting.airborne = 1;
    assert(safety_supervisor_classify(&waiting, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_TASK_WAIT);
    waiting.takeoff_entry_window = 1;
    assert(safety_supervisor_classify(&waiting, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_NORMAL && decision.evidence == waiting.evidence);
    waiting.request_landing = 1;
    assert(safety_supervisor_classify(&waiting, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_EMERGENCY);
    waiting.request_landing = 0; waiting.attitude_stable = 0;
    assert(safety_supervisor_classify(&waiting, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_ATTITUDE_RECOVERY);
    waiting.attitude_stable = 1; waiting.impact_detected = 1;
    assert(safety_supervisor_classify(&waiting, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_ATTITUDE_RECOVERY);
    waiting.impact_detected = 0; waiting.takeoff_entry_window = 0;
    waiting.airborne = 0; waiting.request_landing = 1;
    assert(safety_supervisor_classify(&waiting, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_EMERGENCY && decision.request_landing);
    waiting.request_landing = 0; waiting.attitude_stable = 0;
    assert(safety_supervisor_classify(&waiting, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_ATTITUDE_RECOVERY);
    waiting.attitude_stable = 1; waiting.impact_detected = 1;
    assert(safety_supervisor_classify(&waiting, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_ATTITUDE_RECOVERY);

    AttitudeHealthInput attitude = {
        .roll_deg = 20.0f,
        .pitch_deg = 0.0f,
        .valid = 1,
    };
    AttitudeHealthPolicy attitude_policy = {
        .max_abs_angle_deg = 8.0f,
        .max_abs_rate_dps = 30.0f,
    };
    input.evidence = SAFETY_EVIDENCE_NONE;
    input.impact_detected = 0;
    input.attitude_stable = 1;
    input.attitude = &attitude;
    input.attitude_policy = &attitude_policy;
    assert(safety_supervisor_classify(&input, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_ATTITUDE_RECOVERY);
    assert((decision.evidence & SAFETY_EVIDENCE_ATTITUDE_UNSTABLE) != 0);

    HealthObservation health = {0};
    health.flow.state = HEALTH_SOURCE_FRESH;
    health.flow.quality_valid = 1;
    health.flow.quality = 10;
    health.range.state = HEALTH_SOURCE_FRESH;
    health.range.quality_valid = 1;
    health.range.quality = 90;
    health.gyro.state = HEALTH_SOURCE_FRESH;
    health.msp.state = HEALTH_SOURCE_FRESH;
    SafetyEvidencePolicy evidence_policy = {
        .flow_quality_min = 20,
        .range_quality_min = 30,
    };
    uint32_t evidence = 0;
    assert(safety_evidence_from_health(&health, &evidence_policy, &evidence) == 0);
    assert((evidence & SAFETY_EVIDENCE_FLOW_LOW_QUALITY) != 0);
    assert((evidence & SAFETY_EVIDENCE_RANGE_LOW_QUALITY) == 0);
    assert((evidence & SAFETY_EVIDENCE_FLOW_SILENT) == 0);

    health.flow.quality_valid = 0;
    health.flow.state = HEALTH_SOURCE_STALE;
    assert(safety_evidence_from_health(&health, &evidence_policy, &evidence) == 0);
    assert((evidence & SAFETY_EVIDENCE_FLOW_SILENT) != 0);

    SafetySupervisorInput retry = {.attitude_stable = 1, .airborne = 1,
        .request_landing = 1, .landing_retry_window = 1,
        .position_hold_available = 1, .flow_available = 1};
    assert(safety_supervisor_classify(&retry, &decision) == 0);
    assert(decision.level == SAFETY_LEVEL_AIRBORNE_HOLD);
    assert(decision.request_position_hold && !decision.request_landing);
    retry.impact_detected = 1;
    assert(safety_supervisor_classify(&retry, &decision) == 0);
    assert(decision.request_attitude_recovery);
    retry.impact_detected = 0; retry.attitude_stable = 0;
    assert(safety_supervisor_classify(&retry, &decision) == 0);
    assert(decision.request_attitude_recovery);
    retry.attitude_stable = 1;
    const uint32_t blockers[] = {SAFETY_EVIDENCE_RANGE_SILENT,
        SAFETY_EVIDENCE_FLOW_SILENT, SAFETY_EVIDENCE_GYRO_UNAVAILABLE,
        SAFETY_EVIDENCE_MSP_UNAVAILABLE, SAFETY_EVIDENCE_LOW_BATTERY};
    for (unsigned i = 0; i < sizeof(blockers) / sizeof(blockers[0]); ++i) {
        retry.evidence = blockers[i];
        assert(safety_supervisor_classify(&retry, &decision) == 0);
        assert(decision.request_landing && !decision.request_position_hold);
    }
    puts("safety supervisor decision reset PASS");
    return 0;
}
