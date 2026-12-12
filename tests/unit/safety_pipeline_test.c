#include "safety_pipeline.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    SafetyPipeline pipeline;
    RecoveryOutput output;
    SafetySupervisorInput input = {
        .evidence = SAFETY_EVIDENCE_FLOW_SILENT,
        .committed_segment = 1,
        .flow_available = 0,
        .attitude_stable = 1,
        .position_hold_available = 0,
    };

    safety_pipeline_init(&pipeline);
    assert(safety_pipeline_step(&pipeline, &input, &output) == 0);
    assert(output.state == RECOVERY_STATE_IDLE);
    assert(output.pause_task == 0);
    assert(output.request_sensor_reacquire == 1);
    assert(output.request_flow_serial_reopen == 1);

    input.evidence = SAFETY_EVIDENCE_IMPACT;
    input.committed_segment = 0;
    input.impact_source = IMPACT_SOURCE_DOORFRAME;
    assert(safety_pipeline_step(&pipeline, &input, &output) == 0);
    assert(output.state == RECOVERY_STATE_ATTITUDE);
    assert(output.cancel_forward == 1);
    assert(output.level_attitude == 1);
    assert(output.impact_source == IMPACT_SOURCE_DOORFRAME);

    input.evidence = SAFETY_EVIDENCE_NONE;
    input.attitude_stable = 1;
    input.flow_available = 1;
    input.position_hold_available = 1;
    assert(safety_pipeline_step(&pipeline, &input, &output) == 0);
    assert(output.state == RECOVERY_STATE_POSITION_HOLD);
    assert(output.request_position_hold == 1);

    MissionStepOutput task_output = {0};
    task_output.control_valid = 1;
    task_output.control.valid = 1;
    input.evidence = SAFETY_EVIDENCE_IMPACT;
    input.flow_available = 0;
    input.position_hold_available = 0;
    assert(safety_pipeline_apply(&pipeline, &input, &task_output,
                                 &output) == 0);
    assert(task_output.control_valid == 0);
    assert(task_output.control.valid == 0);

    puts("safety pipeline orchestration PASS");
    return 0;
}
