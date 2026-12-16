#include "flight_runtime.h"

#include <string.h>

/* Bind the raw-image producer without sharing the policy callback context. */
int flight_runtime_set_vision_provider(FlightRuntime *r, void *c, flight_vision_update_fn f)
{ if (!r) return -1; r->vision_context=c; r->update_vision=f; return 0; }

/* Association is distinct from both detection and resident mission observation. */
int flight_runtime_set_target_vision_adapter(FlightRuntime *r, void *c, flight_vision_update_fn f)
{ if (!r) return -1; r->adapter_context=c; r->update_target_vision=f; return 0; }

/* Refresh the same monotonic domain after potentially slow capture/detection. */
int flight_runtime_set_clock(FlightRuntime *r, void *c, flight_time_read_fn f)
{ if (!r) return -1; r->clock_context=c;r->read_clock=f;return 0; }

/* Never move a tick clock backwards or stamp future results as current. */
static int refresh_clock(FlightRuntime *r, uint64_t *now)
{
    if (!r->read_clock) return 0;
    uint64_t t=r->read_clock(r->clock_context);
    if (!t || t<*now) return -1;
    *now=t;return 0;
}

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
    if (refresh_clock(runtime,&now_us)) return -11;
    if (runtime->update_context &&
        runtime->update_context(runtime->policy_context, &snapshot, now_us) != 0) return -6;
    if (runtime->update_vision && runtime->update_vision(runtime->vision_context, &snapshot, now_us)) return -9;
    if (refresh_clock(runtime,&now_us)) return -11;
    if (runtime->update_target_vision && runtime->update_target_vision(runtime->adapter_context, &snapshot, now_us)) return -10;
    if (refresh_clock(runtime,&now_us)) return -11;
    output->timestamp_us=now_us;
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
