#include "safety_pipeline.h"

#include <string.h>

void safety_pipeline_init(SafetyPipeline *pipeline)
{
    if (!pipeline) return;
    memset(pipeline, 0, sizeof(*pipeline));
    recovery_manager_init(&pipeline->recovery);
}

int safety_pipeline_step(SafetyPipeline *pipeline,
                         const SafetySupervisorInput *input,
                         RecoveryOutput *output)
{
    if (!pipeline || !input || !output) return -1;

    SafetyDecision decision;
    if (safety_supervisor_classify(input, &decision) != 0)
        return -1;
    pipeline->last_decision = decision;

    RecoveryInput recovery_input = {
        .safety = decision,
        .flow_available = input->flow_available,
        .attitude_stable = decision.attitude_stable,
        .position_hold_available = input->position_hold_available,
    };
    recovery_manager_step(&pipeline->recovery, &recovery_input, output);
    return 0;
}

int safety_pipeline_apply(SafetyPipeline *pipeline,
                          const SafetySupervisorInput *input,
                          MissionStepOutput *task_output,
                          RecoveryOutput *recovery_output)
{
    if (!task_output || !recovery_output) return -1;
    if (safety_pipeline_step(pipeline, input, recovery_output) != 0)
        return -1;
    recovery_output_apply(recovery_output, task_output);
    return 0;
}
