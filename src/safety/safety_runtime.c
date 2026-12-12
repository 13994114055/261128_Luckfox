#include "safety_runtime.h"

#include <math.h>
#include <string.h>

static int observation_policy_valid(const HealthObservationPolicy *policy)
{
    return policy->camera.max_age_us != 0 && policy->flow.max_age_us != 0 &&
           policy->range.max_age_us != 0 && policy->attitude.max_age_us != 0 &&
           policy->gyro.max_age_us != 0 && policy->accel.max_age_us != 0 &&
           policy->msp.max_age_us != 0;
}

int safety_runtime_init(SafetyRuntime *runtime,
                        const SafetyRuntimeConfig *config)
{
    if (!runtime || !config ||
        !observation_policy_valid(&config->health_policy) ||
        config->attitude_policy.max_abs_angle_deg < 0.0f ||
        config->attitude_policy.max_abs_rate_dps < 0.0f)
        return -1;
    memset(runtime, 0, sizeof(*runtime));
    runtime->config = *config;
    safety_pipeline_init(&runtime->pipeline);
    return 0;
}

void safety_runtime_set_msp_health(SafetyRuntime *runtime,
                                   const HealthSourceInput *msp_health)
{
    if (!runtime || !msp_health) return;
    runtime->config.msp_health = *msp_health;
}

void safety_runtime_set_aircraft_state(SafetyRuntime *runtime,
                                       uint8_t airborne,
                                       uint8_t position_hold_available)
{
    if (!runtime) return;
    runtime->config.airborne = (uint8_t)(airborne != 0);
    runtime->config.position_hold_available =
        (uint8_t)(position_hold_available != 0);
}

int safety_runtime_report_impact(SafetyRuntime *runtime,
                                 ImpactSource source)
{
    if (!runtime || source == IMPACT_SOURCE_NONE)
        return -1;
    runtime->pending_impact_source = source;
    return 0;
}

void safety_runtime_request_landing(SafetyRuntime *runtime)
{
    if (!runtime) return;
    runtime->landing_requested = 1;
    runtime->recovery.request_landing = 1;
    runtime->recovery.pause_task = 1;
    runtime->recovery.cancel_forward = 1;
}

int safety_runtime_apply(void *context,
                         const SensorSnapshot *snapshot,
                         uint64_t now_us,
                         MissionStepOutput *task_output)
{
    SafetyRuntime *runtime = context;
    if (!runtime || !snapshot || !task_output) return -1;

    if (task_output->request_landing ||
        (runtime->config.airborne &&
         (task_output->state == MISSION_STATE_FAILED ||
          task_output->state == MISSION_STATE_ABORTED || task_output->fault_code)))
        safety_runtime_request_landing(runtime);

    uint8_t impact_detected = task_output->impact_detected;
    ImpactSource impact_source = task_output->impact_source;
    if (runtime->pending_impact_source != IMPACT_SOURCE_NONE) {
        impact_detected = 1;
        impact_source = runtime->pending_impact_source;
        runtime->pending_impact_source = IMPACT_SOURCE_NONE;
    }
    if (impact_source != IMPACT_SOURCE_NONE)
        impact_detected = 1;
    task_output->impact_detected = impact_detected;
    task_output->impact_source = impact_source;

    const HealthObservationInput observation_input = {
        .snapshot = snapshot,
        .msp = &runtime->config.msp_health,
    };
    if (health_observation_from_snapshot(&observation_input,
                                         &runtime->config.health_policy,
                                         now_us,
                                         &runtime->health) != 0)
        return -2;

    uint32_t evidence = 0;
    if (safety_evidence_from_health(&runtime->health,
                                    &runtime->config.evidence_policy,
                                    &evidence) != 0)
        return -3;
    if (impact_detected)
        evidence |= SAFETY_EVIDENCE_IMPACT;

    const uint8_t posture_sources_fresh =
        (uint8_t)(runtime->health.attitude.state == HEALTH_SOURCE_FRESH &&
                  runtime->health.gyro.state == HEALTH_SOURCE_FRESH &&
                  snapshot->flight.attitude_valid && snapshot->flight.gyro_valid);
    const AttitudeHealthInput attitude = {
        .roll_deg = snapshot->flight.roll_deg,
        .pitch_deg = snapshot->flight.pitch_deg,
        .roll_rate_dps = snapshot->flight.gyro_dps[0],
        .pitch_rate_dps = snapshot->flight.gyro_dps[1],
        .yaw_rate_dps = snapshot->flight.gyro_dps[2],
        .valid = posture_sources_fresh,
    };
    const uint8_t flow_available =
        (uint8_t)(runtime->health.flow.state == HEALTH_SOURCE_FRESH &&
                  (!runtime->health.flow.quality_valid ||
                   runtime->health.flow.quality >=
                       runtime->config.evidence_policy.flow_quality_min));
    const SafetySupervisorInput supervisor_input = {
        .health = &runtime->health,
        .evidence = evidence,
        .airborne = runtime->config.airborne,
        .committed_segment = task_output->committed_segment,
        .impact_detected = impact_detected,
        .impact_source = impact_source,
        .flow_available = flow_available,
        .attitude_stable = 0,
        .attitude = &attitude,
        .attitude_policy = &runtime->config.attitude_policy,
        .position_hold_available = runtime->config.position_hold_available,
        /* Intentional task-commanded yaw maneuver (e.g. mission spin):
         * widens only the yaw-axis stability rate limit this tick. */
        .yaw_rate_expected_dps =
            isfinite(task_output->commanded_yaw_rate_dps) &&
            task_output->commanded_yaw_rate_dps > 0.0f ?
                task_output->commanded_yaw_rate_dps : 0.0f,
        .request_landing = runtime->landing_requested,
        .landing_retry_window = (uint8_t)(runtime->landing_requested &&
            runtime->landing_retry_window && task_output->control_valid &&
            task_output->control.valid && task_output->control.thrust_valid &&
            task_output->request_position_hold && !task_output->fault_code &&
            task_output->state == MISSION_STATE_RUNNING &&
            runtime->health.range.state == HEALTH_SOURCE_FRESH &&
            runtime->health.flow.state == HEALTH_SOURCE_FRESH &&
            runtime->health.gyro.state == HEALTH_SOURCE_FRESH &&
            runtime->health.attitude.state == HEALTH_SOURCE_FRESH &&
            runtime->health.msp.state == HEALTH_SOURCE_FRESH),
        .takeoff_entry_window = (uint8_t)(runtime->takeoff_entry_window &&
            task_output->waiting_for_position_entry &&
            task_output->state == MISSION_STATE_IDLE &&
            !task_output->control_valid && !task_output->control.valid &&
            !task_output->fault_code && !task_output->committed_segment &&
            !runtime->landing_requested),
        .waiting_for_position_entry = (uint8_t)(
            task_output->waiting_for_position_entry && !runtime->config.airborne &&
            task_output->state == MISSION_STATE_IDLE &&
            !task_output->control_valid && !task_output->control.valid &&
            !task_output->fault_code && !task_output->committed_segment &&
            !runtime->landing_requested),
    };
    const int rc = safety_pipeline_apply(&runtime->pipeline, &supervisor_input,
                                         task_output, &runtime->recovery);
    /* Retain the landing destination while attitude recovery takes priority. */
    if (runtime->landing_requested) {
        runtime->recovery.request_landing = 1;
        task_output->request_landing = 1;
    }
    return rc;
}
