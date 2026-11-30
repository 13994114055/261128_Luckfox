#include "mission_task.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static int fake_step(void *context, const SensorSnapshot *snapshot,
                     uint64_t now_us, MissionStepOutput *output)
{
    int *calls = context;
    assert(snapshot->flow.flow_valid == 1);
    assert(now_us == 2000000);
    ++*calls;
    output->state = MISSION_STATE_RUNNING;
    output->control_valid = 1;
    output->control.timestamp_us = now_us;
    output->control.valid = 1;
    output->request_position_hold = 1;
    return 0;
}

int main(void)
{
    SensorSnapshot snapshot;
    MissionStepOutput output;
    MissionTask task;
    int calls = 0;

    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.flow.flow_valid = 1;
    task.name = "fake";
    task.context = &calls;
    task.step = fake_step;

    assert(mission_task_step(&task, &snapshot, 2000000, &output) == 0);
    assert(calls == 1);
    assert(output.state == MISSION_STATE_RUNNING);
    assert(output.control_valid && output.control.valid);
    assert(output.request_position_hold == 1);
    assert(output.request_landing == 0);

    assert(mission_task_step(NULL, &snapshot, 2000000, &output) != 0);
    puts("mission task contract and dispatch PASS");
    return 0;
}
