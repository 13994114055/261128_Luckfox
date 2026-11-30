#include "mission_task.h"

#include <string.h>

void mission_step_output_reset(MissionStepOutput *output, uint64_t now_us)
{
    if (!output) return;
    memset(output, 0, sizeof(*output));
    output->timestamp_us = now_us;
    output->state = MISSION_STATE_IDLE;
}

int mission_task_step(const MissionTask *task,
                      const SensorSnapshot *snapshot,
                      uint64_t now_us,
                      MissionStepOutput *output)
{
    if (!task || !task->step || !snapshot || !output) return -1;
    mission_step_output_reset(output, now_us);
    return task->step(task->context, snapshot, now_us, output);
}
