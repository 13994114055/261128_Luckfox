#ifndef LUCKFOX_SAFETY_PIPELINE_H
#define LUCKFOX_SAFETY_PIPELINE_H

#include "recovery_manager.h"

typedef struct {
    RecoveryManager recovery;
    SafetyDecision last_decision;
} SafetyPipeline;

void safety_pipeline_init(SafetyPipeline *pipeline);

/* One pure orchestration step: classify evidence, then advance recovery.
 * Hardware actions remain represented by RecoveryOutput requests. */
int safety_pipeline_step(SafetyPipeline *pipeline,
                         const SafetySupervisorInput *input,
                         RecoveryOutput *output);

/* Run one safety step and apply its generic override to an application task
 * output in the same call. */
int safety_pipeline_apply(SafetyPipeline *pipeline,
                          const SafetySupervisorInput *input,
                          MissionStepOutput *task_output,
                          RecoveryOutput *recovery_output);

#endif
