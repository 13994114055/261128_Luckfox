#include "flight_runtime.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    int snapshot_calls;
    int send_calls;
    int safety_calls;
} FakeIo;

static int read_snapshot(void *context, SensorSnapshot *snapshot,
                         uint64_t now_us)
{
    FakeIo *io = context;
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->timestamp_us = now_us;
    snapshot->flow.flow_valid = 1;
    ++io->snapshot_calls;
    return 0;
}

static int task_step(void *context, const SensorSnapshot *snapshot,
                     uint64_t now_us, MissionStepOutput *output)
{
    (void)context;
    assert(snapshot->flow.flow_valid == 1);
    output->state = MISSION_STATE_RUNNING;
    output->control_valid = 1;
    output->control.timestamp_us = now_us;
    output->control.valid = 1;
    return 0;
}

static int send_control(void *context, const ControlIntent *control)
{
    FakeIo *io = context;
    assert(control->valid == 1);
    ++io->send_calls;
    return 0;
}

static int safety_apply(void *context, const SensorSnapshot *snapshot,
                        uint64_t now_us, MissionStepOutput *output)
{
    FakeIo *io = context;
    assert(snapshot->timestamp_us == now_us);
    ++io->safety_calls;
    output->control_valid = 0;
    return 0;
}

int main(void)
{
    FakeIo io = {0};
    MissionStepOutput output;
    FlightRuntime runtime;
    memset(&runtime, 0, sizeof(runtime));
    runtime.sensor_context = &io;
    runtime.read_snapshot = read_snapshot;
    runtime.task.name = "fake";
    runtime.task.step = task_step;
    runtime.control_context = &io;
    runtime.send_control = send_control;
    runtime.safety_context = &io;
    runtime.safety_apply = safety_apply;

    assert(flight_runtime_step(&runtime, 3000000, &output) == 0);
    assert(io.snapshot_calls == 1 && io.safety_calls == 1 &&
           io.send_calls == 0);
    assert(output.state == MISSION_STATE_RUNNING);

    runtime.safety_apply = NULL;
    runtime.send_control = NULL;
    assert(flight_runtime_step(&runtime, 3020000, &output) == -5);
    assert(io.snapshot_calls == 2 && io.send_calls == 0);

    puts("flight runtime sequencing and callback boundaries PASS");
    return 0;
}
