#include "flight_runtime.h"

#include <string.h>

/* Bind common context, resident observation and final arbitration. Legacy direct
 * intents remain compatible with a zero-initialized runtime and no requests. */
int flight_runtime_set_policy(FlightRuntime *r, void *context,
                               flight_context_update_fn update,
                               flight_observe_fn observe,
                               flight_output_resolve_fn resolve)
{
    if (!r) return -1;
    r->policy_context = context;
    r->update_context = update;
    r->observe = observe;
    r->resolve_output = resolve;
    return 0;
}

/* One hardware snapshot is enriched, observed, passed to the current task, then
 * resolved by public policy. Requests without a resolver fail closed (-7).
 * Context/observer errors are -6/-8 and must enter the caller's health chain. */
int flight_runtime_step(FlightRuntime *runtime,
                        uint64_t now_us,
                        MissionStepOutput *output)
{
    SensorSnapshot snapshot;
    ControlIntent resolved;
    if (!runtime || !runtime->read_snapshot || !output ||
        (!runtime->task.step && !runtime->observe))
        return -1;

    memset(&snapshot, 0, sizeof(snapshot));
    mission_step_output_reset(output, now_us);
    if (runtime->read_snapshot(runtime->sensor_context, &snapshot, now_us) != 0)
        return -2;
    if (runtime->update_context &&
        runtime->update_context(runtime->policy_context, &snapshot, now_us) != 0) return -6;
    if (runtime->observe &&
        runtime->observe(runtime->policy_context, &snapshot, now_us) != 0) return -8;
    if (runtime->task.step && mission_task_step(&runtime->task, &snapshot, now_us, output) != 0)
        return -3;

    memset(&resolved, 0, sizeof(resolved));
    if (runtime->resolve_output) {
        if (runtime->resolve_output(runtime->policy_context, &snapshot, output,
                                      now_us, &resolved) != 0) return -7;
        if (!resolved.valid) return 0;
    } else {
        if (output->search_motion.valid || output->request_position_hold ||
            output->request_landing || output->assessment.assessment_id ||
            output->assessment.action.valid) return -7;
        if (!output->control_valid) return 0;
        if (!output->control.valid) return -4;
        resolved = output->control;
    }
    if (!runtime->send_control) return -4;
    if (runtime->send_control(runtime->control_context,
                              &resolved) != 0)
        return -5;
    return 0;
}
