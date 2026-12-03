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

    puts("snapshot-to-supervisor safety runtime integration PASS");
    return 0;
}
