#include "flight_runtime.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    int snapshot_calls;
    int send_calls;
    int safety_calls;
    int read_rc, task_rc, safety_rc, send_rc;
    int replace_control;
    int expect_task_failure;
    uint64_t completion_us, entry_us, task_us, safety_us, sent_us;
    int task_calls;
} FakeIo;

static int read_snapshot(void *context, SensorSnapshot *snapshot,
                         uint64_t now_us)
{
    FakeIo *io = context;
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->timestamp_us = now_us;
    snapshot->completed_timestamp_us = io->completion_us;
    io->entry_us = now_us;
    snapshot->flow.flow_valid = 1;
    ++io->snapshot_calls;
    return io->read_rc;
}

static int task_step(void *context, const SensorSnapshot *snapshot,
                     uint64_t now_us, MissionStepOutput *output)
{
    FakeIo *io = context;
    assert(snapshot->flow.flow_valid == 1);
    assert(snapshot->timestamp_us == io->entry_us);
    assert(now_us == (io->completion_us ? io->completion_us : io->entry_us));
    io->task_us = now_us;
    ++io->task_calls;
    output->state = MISSION_STATE_RUNNING;
    output->control_valid = 1;
    output->control.timestamp_us = now_us;
    output->control.valid = 1;
    output->control.throttle_us_valid = 1;
    output->control.throttle_us = 1900;
    output->impact_detected = 1;
    output->impact_source = IMPACT_SOURCE_UNKNOWN_EXTERNAL;
    return io->task_rc;
}

static int send_control(void *context, const ControlIntent *control)
{
    FakeIo *io = context;
    assert(control->valid == 1);
    assert(control->throttle_us == 1430 || !io->replace_control);
    ++io->send_calls;
    io->sent_us = control->timestamp_us;
    return io->send_rc;
}

static int safety_apply(void *context, const SensorSnapshot *snapshot,
                        uint64_t now_us, MissionStepOutput *output)
{
    FakeIo *io = context;
    assert(snapshot->timestamp_us == io->entry_us);
    assert(now_us == (io->completion_us ? io->completion_us : io->entry_us));
    io->safety_us = now_us;
    ++io->safety_calls;
    if (io->expect_task_failure) {
        assert(output->state == MISSION_STATE_FAILED);
        assert(output->fault_code == io->task_rc);
        assert(!output->control_valid && !output->control.valid);
        assert(!output->control.throttle_us_valid);
        assert(output->control.throttle_us == 0);
        assert(output->impact_detected);
        assert(output->impact_source == IMPACT_SOURCE_UNKNOWN_EXTERNAL);
    }
    output->control_valid = 0;
    if (io->replace_control) {
        output->control_valid = 1;
        output->control.valid = 1;
        output->control.timestamp_us = now_us;
        output->control.throttle_us_valid = 1;
        output->control.throttle_us = 1430; /* Synthetic, not flight tuning. */
    }
    return io->safety_rc;
}

static void test_completion_clock(void)
{
    FakeIo io = {.completion_us = 1005000, .replace_control = 1};
    FlightRuntime runtime = {.sensor_context = &io, .read_snapshot = read_snapshot,
        .task = {.context = &io, .step = task_step},
        .safety_context = &io, .safety_apply = safety_apply,
        .control_context = &io, .send_control = send_control};
    MissionStepOutput out;
    assert(flight_runtime_step(&runtime, 1000000, &out) == 0);
    assert(io.task_us == 1005000 && io.safety_us == 1005000 && io.sent_us == 1005000);
    assert(out.timestamp_us == 1005000 && runtime.step_timestamp_us == 1005000);
    assert(runtime.last_observation_us == 1005000 && runtime.control_sent);
    assert(io.snapshot_calls == 1 && io.task_calls == 1 &&
            io.safety_calls == 1 && io.send_calls == 1);
    for (unsigned bad = 0; bad < 4; ++bad) {
        const uint64_t entry = bad == 1 ? 1004000 : bad == 2 ? 1005000 : 1010000;
        io.completion_us = bad == 0 ? entry - 1 : bad == 1 ? 1006000 :
                           bad == 2 ? 0 : 1004000;
        assert(flight_runtime_step(&runtime, entry, &out) == -2);
        assert(!runtime.step_timestamp_us && !runtime.control_sent && !out.control_valid);
        assert(runtime.last_observation_us == 1005000);
        assert(io.task_calls == 1 && io.safety_calls == 1 && io.send_calls == 1);
    }
    io.completion_us = 0; /* Existing nonblocking providers retain entry clock. */
    assert(flight_runtime_step(&runtime, 1020000, &out) == 0);
    assert(io.task_us == 1020000 && io.safety_us == 1020000 && io.sent_us == 1020000);
    io.completion_us = 1040000;
    io.task_rc = -17; io.expect_task_failure = 1;
    assert(flight_runtime_step(&runtime, 1030000, &out) == -3);
    assert(runtime.control_sent && io.sent_us == 1040000);
    assert(io.task_calls == 3 && io.safety_calls == 3 && io.send_calls == 3);
    io.read_rc = -1;
    assert(flight_runtime_step(&runtime, 1050000, &out) == -2);
    assert(!runtime.step_timestamp_us && runtime.last_observation_us == 1040000);
    assert(io.task_calls == 3 && io.safety_calls == 3 && io.send_calls == 3);
}

int main(void)
{
    test_completion_clock();
    FakeIo io = {0};
    MissionStepOutput output;
    FlightRuntime runtime;
    memset(&runtime, 0, sizeof(runtime));
    runtime.sensor_context = &io;
    runtime.read_snapshot = read_snapshot;
    runtime.task.name = "fake";
    runtime.task.context = &io;
    runtime.task.step = task_step;
    runtime.control_context = &io;
    runtime.send_control = send_control;
    runtime.safety_context = &io;
    runtime.safety_apply = safety_apply;

    assert(flight_runtime_step(&runtime, 3000000, &output) == 0);
    assert(io.snapshot_calls == 1 && io.safety_calls == 1 &&
           io.send_calls == 0);
    assert(output.state == MISSION_STATE_RUNNING);
    assert(!runtime.control_sent);

    /* A failed task cannot bypass safety or leak its partial control. */
    io.task_rc = -17;
    io.expect_task_failure = 1;
    assert(flight_runtime_step(&runtime, 3001000, &output) == -3);
    assert(io.safety_calls == 2 && io.send_calls == 0);
    assert(!runtime.control_sent && !output.control_valid);

    /* Preserve the task fault while sending an explicit safety replacement. */
    io.replace_control = 1;
    assert(flight_runtime_step(&runtime, 3002000, &output) == -3);
    assert(io.safety_calls == 3 && io.send_calls == 1);
    assert(runtime.control_sent && output.state == MISSION_STATE_FAILED);
    assert(output.fault_code == -17);

    /* Safety and transport failure must not claim a successful control send. */
    io.safety_rc = -1;
    assert(flight_runtime_step(&runtime, 3003000, &output) == -4);
    assert(!runtime.control_sent && !output.control_valid);
    assert(!output.control.valid && io.send_calls == 1);
    io.safety_rc = 0;
    io.send_rc = -1;
    assert(flight_runtime_step(&runtime, 3004000, &output) == -6);
    assert(!runtime.control_sent && io.send_calls == 2);
    io.send_rc = 0;

    /* Read failure resets the receipt and cannot run safety on fake data. */
    assert(flight_runtime_step(&runtime, 3004500, &output) == -3);
    assert(runtime.control_sent && io.send_calls == 3);
    io.read_rc = -1;
    int safety_calls = io.safety_calls;
    assert(flight_runtime_step(&runtime, 3005000, &output) == -2);
    assert(!runtime.control_sent && io.safety_calls == safety_calls);
    io.read_rc = 0;

    runtime.safety_apply = NULL;
    assert(flight_runtime_step(&runtime, 3006000, &output) == -3);
    assert(!runtime.control_sent && !output.control_valid);
    assert(io.send_calls == 3);

    io.task_rc = 0;
    runtime.safety_apply = NULL;
    runtime.send_control = NULL;
    assert(flight_runtime_step(&runtime, 3020000, &output) == -5);
    assert(!runtime.control_sent && io.send_calls == 3);

    puts("flight runtime sequencing and callback boundaries PASS");
    return 0;
}
