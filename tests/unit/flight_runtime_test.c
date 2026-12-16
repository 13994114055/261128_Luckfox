#include "flight_runtime.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    int snapshot_calls;
    int send_calls;
    uint64_t clock_us, seen_raw_us, seen_adapter_us;
    int fail_raw, fail_adapter;
} FakeIo;

/* Slow capture/detection advances the shared clock within one application tick. */
static uint64_t read_clock(void *context)
{ FakeIo *io=context;return io->clock_us; }

/* A detector can finish later than capture without changing capture evidence. */
static int raw_update(void *context,SensorSnapshot *s,uint64_t now)
{
    FakeIo *io=context;(void)s;io->seen_raw_us=now;io->clock_us+=100;
    return io->fail_raw;
}

/* Associated evidence is checked against post-detection time, not loop start. */
static int adapter_update(void *context,SensorSnapshot *s,uint64_t now)
{
    FakeIo *io=context;(void)s;io->seen_adapter_us=now;io->clock_us+=100;
    return io->fail_adapter;
}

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

    assert(flight_runtime_step(&runtime, 3000000, &output) == 0);
    assert(io.snapshot_calls == 1 && io.send_calls == 1);
    assert(output.state == MISSION_STATE_RUNNING);

    runtime.send_control = NULL;
    assert(flight_runtime_step(&runtime, 3020000, &output) == -4);
    assert(io.snapshot_calls == 2 && io.send_calls == 1);

    runtime.send_control=send_control;
    flight_runtime_set_clock(&runtime,&io,read_clock);
    flight_runtime_set_vision_provider(&runtime,&io,raw_update);
    flight_runtime_set_target_vision_adapter(&runtime,&io,adapter_update);
    io.clock_us=4000100;
    assert(flight_runtime_step(&runtime,4000000,&output)==0);
    assert(io.seen_raw_us==4000100 && io.seen_adapter_us==4000200);
    assert(output.timestamp_us==4000300 && output.control.timestamp_us==4000300);
    int sent=io.send_calls;
    io.clock_us=0;assert(flight_runtime_step(&runtime,4000400,&output)==-11);
    io.clock_us=4000300;assert(flight_runtime_step(&runtime,4000400,&output)==-11);
    io.clock_us=4000500;io.fail_raw=1;
    assert(flight_runtime_step(&runtime,4000400,&output)==-9);
    io.fail_raw=0;io.fail_adapter=1;
    assert(flight_runtime_step(&runtime,4000400,&output)==-10);
    assert(io.send_calls==sent);

    puts("flight runtime sequencing and callback boundaries PASS");
    return 0;
}
