#include "safety_runtime.h"

#include <assert.h>
#include <stdio.h>

static void make_fresh_snapshot(SensorSnapshot *snapshot, uint64_t now_us)
{
    *snapshot = (SensorSnapshot){0};
    snapshot->timestamp_us = now_us;
    snapshot->flow.timestamp_us = now_us;
    snapshot->flow.range_timestamp_us = now_us;
    snapshot->flow.flow_valid = 1;
    snapshot->flow.range_valid = 1;
    snapshot->flow.flow_quality = 80;
    snapshot->flow.range_quality = 80;
    snapshot->flight.attitude_timestamp_us = now_us;
    snapshot->flight.gyro_timestamp_us = now_us;
    snapshot->flight.attitude_valid = 1;
    snapshot->flight.gyro_valid = 1;
}

int main(void)
{
    const SafetyRuntimeConfig config = {
        .health_policy = {
            .camera = {.max_age_us = 100000},
            .flow = {.max_age_us = 100000},
            .range = {.max_age_us = 100000},
            .attitude = {.max_age_us = 100000},
            .gyro = {.max_age_us = 100000},
            .accel = {.max_age_us = 100000},
            .msp = {.max_age_us = 100000},
        },
        .evidence_policy = {.flow_quality_min = 20,
                            .range_quality_min = 20},
        .attitude_policy = {.max_abs_angle_deg = 8.0f,
                            .max_abs_rate_dps = 30.0f},
        .msp_health = {.timestamp_us = 950000,
                       .observed = 1, .valid = 1},
        .airborne = 1,
        .position_hold_available = 1,
    };
    SafetyRuntime runtime;
    SafetyRuntimeConfig invalid_config = config;
    invalid_config.health_policy.gyro.max_age_us = 0;
    assert(safety_runtime_init(&runtime, &invalid_config) == -1);
    assert(safety_runtime_init(&runtime, &config) == 0);

    SensorSnapshot snapshot;
    make_fresh_snapshot(&snapshot, 1000000);
    snapshot.flow.flow_quality = 10;
    MissionStepOutput task_output = {0};
    task_output.control_valid = 1;
    task_output.control.valid = 1;
    task_output.committed_segment = 1;
    assert(safety_runtime_apply(&runtime, &snapshot, 1000000,
                                &task_output) == 0);
    assert(task_output.control_valid == 1);
    assert((runtime.pipeline.last_decision.evidence &
            SAFETY_EVIDENCE_FLOW_LOW_QUALITY) != 0);
    assert(runtime.pipeline.last_decision.attitude_stable == 1);

    assert(safety_runtime_report_impact(&runtime,
                                        IMPACT_SOURCE_UNKNOWN_EXTERNAL) == 0);
    task_output.control_valid = 1;
    task_output.control.valid = 1;
    assert(safety_runtime_apply(&runtime, &snapshot, 1010000,
                                &task_output) == 0);
    assert(task_output.control_valid == 0);
    assert(runtime.pipeline.last_decision.impact_source ==
           IMPACT_SOURCE_UNKNOWN_EXTERNAL);
    assert(runtime.pending_impact_source == IMPACT_SOURCE_NONE);
    assert(task_output.impact_source == IMPACT_SOURCE_UNKNOWN_EXTERNAL);

    make_fresh_snapshot(&snapshot, 1020000);
    snapshot.flight.roll_deg = 20.0f;
    task_output.control_valid = 1;
    task_output.control.valid = 1;
    task_output.committed_segment = 0;
    assert(safety_runtime_apply(&runtime, &snapshot, 1020000,
                                &task_output) == 0);
    assert(runtime.recovery.state == RECOVERY_STATE_ATTITUDE);
    assert(task_output.control_valid == 0);
    assert(task_output.request_attitude_recovery == 1);
    assert(task_output.cancel_forward == 1);
    assert((runtime.pipeline.last_decision.evidence &
            SAFETY_EVIDENCE_ATTITUDE_UNSTABLE) != 0);

    make_fresh_snapshot(&snapshot, 1040000);
    task_output.control_valid = 1;
    task_output.control.valid = 1;
    assert(safety_runtime_apply(&runtime, &snapshot, 1040000,
                                &task_output) == 0);
    assert(runtime.recovery.state == RECOVERY_STATE_POSITION_HOLD);
    assert(task_output.request_position_hold == 1);

    SafetyRuntime committed_runtime;
    assert(safety_runtime_init(&committed_runtime, &config) == 0);
    make_fresh_snapshot(&snapshot, 1060000);
    snapshot.flow.timestamp_us = 0;
    snapshot.flow.range_timestamp_us = 0;
    snapshot.flow.flow_valid = 0;
    snapshot.flow.range_valid = 0;
    task_output = (MissionStepOutput){
        .control_valid = 1,
        .committed_segment = 1,
    };
    task_output.control.valid = 1;
    assert(safety_runtime_apply(&committed_runtime, &snapshot, 1060000,
                                &task_output) == 0);
    assert(task_output.control_valid == 1);
    assert(task_output.request_flow_serial_reopen == 1);
    assert(committed_runtime.recovery.request_flow_serial_reopen == 1);
    assert(committed_runtime.recovery.pause_task == 0);
    assert(committed_runtime.pipeline.last_decision.level ==
           SAFETY_LEVEL_NORMAL);

    make_fresh_snapshot(&snapshot, 1080000);
    snapshot.flight.gyro_valid = 0;
    snapshot.flight.gyro_timestamp_us = 0;
    task_output = (MissionStepOutput){.control_valid = 1};
    task_output.control.valid = 1;
    assert(safety_runtime_apply(&committed_runtime, &snapshot, 1080000,
                                &task_output) == 0);
    assert(committed_runtime.health.gyro.state == HEALTH_SOURCE_UNKNOWN);
    assert(committed_runtime.pipeline.last_decision.level ==
           SAFETY_LEVEL_ATTITUDE_RECOVERY);
    assert(task_output.control_valid == 0);

    /* Ordinary airborne task failure requests recovery/landing, never ARM.
     * Unstable attitude is recovered first; landing remains the destination. */
    SafetyRuntime failed_runtime;
    assert(safety_runtime_init(&failed_runtime, &config) == 0);
    make_fresh_snapshot(&snapshot, 1100000);
    snapshot.flight.roll_deg = 20.0f;
    task_output = (MissionStepOutput){
        .state = MISSION_STATE_FAILED, .fault_code = -12,
    };
    assert(safety_runtime_apply(&failed_runtime, &snapshot, 1100000,
                                &task_output) == 0);
    assert(failed_runtime.recovery.state == RECOVERY_STATE_ATTITUDE);
    assert(task_output.request_landing && failed_runtime.landing_requested);
    assert(!task_output.control_valid && !task_output.control.arm_valid);
    make_fresh_snapshot(&snapshot, 1120000);
    task_output = (MissionStepOutput){.state = MISSION_STATE_RUNNING};
    assert(safety_runtime_apply(&failed_runtime, &snapshot, 1120000,
                                &task_output) == 0);
    assert(failed_runtime.recovery.state == RECOVERY_STATE_LANDING);
    assert(task_output.request_landing && !task_output.control_valid);
    assert(!task_output.control.arm_valid);

    /* A declared preflight wait suppresses ONLY expected missing-flow action.
     * It cannot hide a control-bearing output or clear an existing recovery. */
    SafetyRuntimeConfig ground_config = config;
    ground_config.airborne = 0;
    ground_config.msp_health.timestamp_us = 1200000;
    SafetyRuntime ground_wait;
    assert(safety_runtime_init(&ground_wait, &ground_config) == 0);
    make_fresh_snapshot(&snapshot, 1200000);
    snapshot.flow.flow_valid = snapshot.flow.range_valid = 0;
    snapshot.flow.timestamp_us = snapshot.flow.range_timestamp_us = 0;
    task_output = (MissionStepOutput){.state = MISSION_STATE_IDLE,
                                     .waiting_for_position_entry = 1};
    assert(safety_runtime_apply(&ground_wait, &snapshot, 1200000, &task_output) == 0);
    assert(ground_wait.recovery.state == RECOVERY_STATE_IDLE);
    assert(ground_wait.health.flow.state == HEALTH_SOURCE_UNKNOWN);
    assert(ground_wait.pipeline.last_decision.evidence & SAFETY_EVIDENCE_FLOW_SILENT);
    assert(!task_output.control_valid && !task_output.request_flow_serial_reopen);
    task_output = (MissionStepOutput){.state = MISSION_STATE_IDLE,
        .waiting_for_position_entry = 1, .control_valid = 1,
        .control = {.valid = 1}};
    assert(safety_runtime_apply(&ground_wait, &snapshot, 1200000, &task_output) == 0);
    assert(ground_wait.recovery.state == RECOVERY_STATE_SENSOR_REACQUIRE);
    assert(!task_output.control_valid); /* Malformed claim cannot bypass safety. */
    task_output = (MissionStepOutput){.state = MISSION_STATE_IDLE,
                                     .waiting_for_position_entry = 1};
    assert(safety_runtime_apply(&ground_wait, &snapshot, 1200000, &task_output) == 0);
    assert(ground_wait.recovery.state == RECOVERY_STATE_SENSOR_REACQUIRE);

    /* Only the app's trusted window can extend initial wait into protected
     * launch. It cannot suppress a real control/fault or erase recovery. */
    SafetyRuntime launch_wait;
    assert(safety_runtime_init(&launch_wait, &config) == 0);
    launch_wait.takeoff_entry_window = 1;
    make_fresh_snapshot(&snapshot, 1000000);
    snapshot.flow.flow_valid = snapshot.flow.range_valid = 0;
    snapshot.flow.timestamp_us = snapshot.flow.range_timestamp_us = 0;
    task_output = (MissionStepOutput){.state = MISSION_STATE_IDLE,
                                     .waiting_for_position_entry = 1};
    assert(safety_runtime_apply(&launch_wait, &snapshot, 1000000, &task_output) == 0);
    assert(launch_wait.recovery.state == RECOVERY_STATE_IDLE);
    assert(launch_wait.health.flow.state == HEALTH_SOURCE_UNKNOWN);
    assert(!task_output.control_valid && !task_output.request_flow_serial_reopen);
    task_output = (MissionStepOutput){.state = MISSION_STATE_IDLE,
        .waiting_for_position_entry = 1, .control_valid = 1, .control = {.valid = 1}};
    assert(safety_runtime_apply(&launch_wait, &snapshot, 1000000, &task_output) == 0);
    assert(launch_wait.recovery.state == RECOVERY_STATE_SENSOR_REACQUIRE);
    task_output = (MissionStepOutput){.state = MISSION_STATE_IDLE,
                                     .waiting_for_position_entry = 1};
    assert(safety_runtime_apply(&launch_wait, &snapshot, 1000000, &task_output) == 0);
    assert(launch_wait.recovery.state == RECOVERY_STATE_SENSOR_REACQUIRE);
    task_output = (MissionStepOutput){.state = MISSION_STATE_FAILED, .fault_code = -1,
                                     .waiting_for_position_entry = 1};
    assert(safety_runtime_apply(&launch_wait, &snapshot, 1000000, &task_output) == 0);
    assert(launch_wait.recovery.state == RECOVERY_STATE_LANDING);
    assert(task_output.request_landing);

    /* Retry is not a fault/health bypass. Keep persistent landing intent. */
    for (unsigned bad = 0; bad < 5; ++bad) {
        SafetyRuntime retry;
        assert(safety_runtime_init(&retry, &config) == 0);
        safety_runtime_request_landing(&retry);
        retry.landing_retry_window = 1;
        make_fresh_snapshot(&snapshot, 1000000);
        task_output = (MissionStepOutput){.state = MISSION_STATE_RUNNING,
            .request_position_hold = 1, .control_valid = 1,
            .control = {.valid = 1, .thrust_valid = 1}};
        if (bad == 1) task_output.fault_code = -1;
        if (bad == 2) task_output.control.thrust_valid = 0;
        if (bad == 3) snapshot.flow.range_valid = 0;
        if (bad == 4) snapshot.flow.flow_valid = 0;
        assert(safety_runtime_apply(&retry, &snapshot, 1000000, &task_output) == 0);
        assert(retry.landing_requested && task_output.request_landing);
        assert(retry.recovery.state == (bad == 0 ? RECOVERY_STATE_POSITION_HOLD :
            RECOVERY_STATE_LANDING));
    }
    puts("snapshot-to-supervisor safety runtime integration PASS");
    return 0;
}
