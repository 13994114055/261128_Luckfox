#include "flight_runtime.h"

#include <string.h>

int flight_runtime_step(FlightRuntime *runtime,
                        uint64_t now_us,
                        MissionStepOutput *output)
{
    SensorSnapshot snapshot;
    if (!runtime || !runtime->read_snapshot || !runtime->task.step || !output)
        return -1;

    memset(&snapshot, 0, sizeof(snapshot));
    mission_step_output_reset(output, now_us);
    if (runtime->read_snapshot(runtime->sensor_context, &snapshot, now_us) != 0)
        return -2;
    if (mission_task_step(&runtime->task, &snapshot, now_us, output) != 0)
        return -3;

    if (runtime->safety_apply &&
        runtime->safety_apply(runtime->safety_context, &snapshot, now_us,
                              output) != 0)
        return -4;

    if (!output->control_valid) return 0;
    if (!output->control.valid || !runtime->send_control)
        return -5;
    if (runtime->send_control(runtime->control_context,
                              &output->control) != 0)
        return -6;
    return 0;
}
