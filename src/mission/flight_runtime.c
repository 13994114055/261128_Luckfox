#include "flight_runtime.h"

#include <string.h>

int flight_runtime_step(FlightRuntime *runtime,
                        uint64_t now_us,
                        MissionStepOutput *output)
{
    SensorSnapshot snapshot;
    if (runtime) {
        runtime->control_sent = 0;
        runtime->step_timestamp_us = 0;
    }
    if (!runtime || !runtime->read_snapshot || !runtime->task.step || !output)
        return -1;

    memset(&snapshot, 0, sizeof(snapshot));
    mission_step_output_reset(output, now_us);
    if (runtime->read_snapshot(runtime->sensor_context, &snapshot, now_us) != 0)
        return -2;
    const uint64_t observed_us = snapshot.completed_timestamp_us ?
        snapshot.completed_timestamp_us : now_us;
    if (!observed_us || observed_us < now_us ||
        (runtime->last_observation_us &&
         (now_us < runtime->last_observation_us ||
          observed_us <= runtime->last_observation_us))) return -2;
    runtime->step_timestamp_us = runtime->last_observation_us = observed_us;
    now_us = observed_us;
    mission_step_output_reset(output, now_us);
    const int task_rc = mission_task_step(&runtime->task, &snapshot, now_us,
                                           output);
    if (task_rc != 0) {
        /* Keep task evidence/requests for the safety boundary, but never
         * promote a partly computed or old control from a failed callback. */
        memset(&output->control, 0, sizeof(output->control));
        output->control_valid = 0;
        if (output->state != MISSION_STATE_ABORTED)
            output->state = MISSION_STATE_FAILED;
        if (output->fault_code == 0) output->fault_code = task_rc;
    }

    if (runtime->safety_apply &&
        runtime->safety_apply(runtime->safety_context, &snapshot, now_us,
                              output) != 0) {
        memset(&output->control, 0, sizeof(output->control));
        output->control_valid = 0;
        return -4;
    }

    if (!output->control_valid) return task_rc != 0 ? -3 : 0;
    if (!output->control.valid || !runtime->send_control)
        return -5;
    if (runtime->send_control(runtime->control_context,
                              &output->control) != 0)
        return -6;
    runtime->control_sent = 1;
    return task_rc != 0 ? -3 : 0;
}
