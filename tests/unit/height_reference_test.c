#include "position_hold_task.h"
#include "flight_runtime.h"
#include "height_reference.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    SensorSnapshot snapshot;
    ControlIntent sent;
    unsigned read_count;
    unsigned send_count;
    uint64_t gyro_age_us;
} TestIo;

static int read_snapshot(void *context, SensorSnapshot *snapshot,
                         uint64_t now_us)
{
    TestIo *io = context;
    *snapshot = io->snapshot;
    snapshot->timestamp_us = now_us;
    snapshot->flow.timestamp_us = now_us;
    snapshot->flow.range_timestamp_us = now_us;
    snapshot->flight.timestamp_us = now_us;
    snapshot->flight.attitude_timestamp_us = now_us;
    snapshot->flight.gyro_timestamp_us = now_us - io->gyro_age_us;
    ++io->read_count;
    return 0;
}

static int send_control(void *context, const ControlIntent *control)
{
    TestIo *io = context;
    io->sent = *control;
    ++io->send_count;
    return 0;
}

static void init_climb_test(TestIo *io, PositionHoldTask *hold,
                            FlightRuntime *runtime)
{
    memset(io, 0, sizeof(*io));
    io->snapshot.flow.flow_delta_us = 20000;
    io->snapshot.flow.distance_mm = 1000;
    io->snapshot.flow.flow_quality = 120;
    io->snapshot.flow.range_quality = 255;
    io->snapshot.flow.flow_valid = io->snapshot.flow.range_valid = 1;
    io->snapshot.flight.attitude_valid = 1;
    io->snapshot.flight.gyro_valid = 1; /* synthetic control input only */
    position_hold_task_init(hold);
    *runtime = (FlightRuntime){
        .sensor_context = io, .read_snapshot = read_snapshot,
        .task = position_hold_task_bind(hold),
        .control_context = io, .send_control = send_control,
    };
}

static void test_climb_reference_and_control(void)
{
    TestIo io;
    PositionHoldTask hold;
    FlightRuntime runtime;
    MissionStepOutput output;
    init_climb_test(&io, &hold, &runtime);
    HeightReference reference = {0};
    const uint64_t start = 1000000;
    assert(flight_runtime_step(&runtime, start, &output) == 0);
    assert(hold.controller.core.height_target_m == 1.0f);
    const float initial_thrust = io.sent.thrust_n;

    /* Nonzero relative displacement/bias makes an accidental reset visible.
     * A twin without a climb must retain the identical horizontal state. */
    hold.controller.core.position_north_m = 0.04f;
    hold.controller.core.position_east_m = -0.03f;
    hold.controller.core.horizontal.integral_north_m_s2 = 0.01f;
    hold.controller.core.horizontal.integral_east_m_s2 = -0.02f;
    PositionHoldController level = hold.controller;
    const float target = 1.105f, rate = 0.2f; /* mock inputs, not flight tuning */
    assert(height_reference_start(&reference, hold.controller.core.height_target_m,
                                  target, rate, start) == 0);
    assert(reference.active && hold.controller.core.height_target_m == 1.0f);
    uint64_t now = start;
    const uint64_t intervals[] = {17000, 23000, 31000};
    for (unsigned i = 0; i < 30; ++i) {
        const uint64_t dt = intervals[i % 3];
        const float before = hold.controller.core.height_target_m;
        now += dt;
        float height;
        assert(height_reference_step(&reference, now, &height) == 0);
        assert(position_hold_controller_set_height_target(&hold.controller, height) == 0);
        assert(flight_runtime_step(&runtime, now, &output) == 0);
        const float commanded_height = hold.controller.core.height_target_m;
        const float expected = fminf(target, 1.0f + rate * (now - start) * 1e-6f);
        assert(fabsf(commanded_height - expected) < 2e-7f);
        assert(commanded_height >= before && commanded_height <= target);
        assert(commanded_height - before <= rate * dt * 1e-6f + 2e-7f);
        assert(output.state == MISSION_STATE_RUNNING && output.request_position_hold);
        assert(output.control_valid && io.sent.valid && io.sent.thrust_valid);
        assert(io.sent.thrust_n > initial_thrust);
        SensorSnapshot snapshot;
        assert(read_snapshot(&io, &snapshot, now) == 0);
        ControlIntent level_intent;
        assert(position_hold_controller_step(&level, &snapshot, now,
                                              &level_intent) == 0);
        assert(hold.controller.core.position_north_m == level.core.position_north_m);
        assert(hold.controller.core.position_east_m == level.core.position_east_m);
        assert(hold.controller.core.horizontal.integral_north_m_s2 == level.core.horizontal.integral_north_m_s2);
        assert(hold.controller.core.horizontal.integral_east_m_s2 == level.core.horizontal.integral_east_m_s2);
        assert(io.sent.roll_target_rad == level_intent.roll_target_rad);
        assert(io.sent.pitch_target_rad == level_intent.pitch_target_rad);
        assert(io.sent.yaw_rate_rad_s == level_intent.yaw_rate_rad_s);
    }
    assert(!reference.active && hold.controller.core.height_target_m == target);
    /* Fixed mock range is still 1 m: reference completion is not arrival. */
    assert(fabsf(hold.controller.core.height_m - 1.0f) < 1e-6f);
    assert(io.send_count == 31);
}


static void test_task_takeoff_relative_reference(void)
{
    TestIo io;
    PositionHoldTask hold;
    FlightRuntime runtime;
    MissionStepOutput output;
    HeightReference reference = {0};
    PositionHoldHeightState height;
    init_climb_test(&io, &hold, &runtime);
    io.snapshot.flow.distance_mm = 1030;
    assert(position_hold_controller_set_takeoff_reference(&hold.controller, 0.03f) == 0);
    const uint64_t start = 1000000;
    assert(flight_runtime_step(&runtime, start, &output) == 0);
    assert(position_hold_controller_height_state(&hold.controller, &height) == 0);
    assert(fabsf(height.height_above_takeoff_m - 1.0f) < 1e-6f);
    assert(height_reference_start(&reference, height.target_above_takeoff_m,
                                  1.105f, 0.2f, start) == 0);
    const float hover = io.sent.thrust_n;
    for (unsigned i = 1; i <= 30; ++i) {
        const uint64_t now = start + i * 20000;
        float target;
        assert(height_reference_step(&reference, now, &target) == 0);
        /* The caller owns this wiring, not PositionHoldTask or the PID. */
        assert(position_hold_controller_set_takeoff_height_target(&hold.controller, target) == 0);
        assert(flight_runtime_step(&runtime, now, &output) == 0);
        assert(output.control_valid && io.sent.thrust_n > hover);
        assert(position_hold_controller_height_state(&hold.controller, &height) == 0);
        assert(fabsf(height.target_above_takeoff_m - target) < 1e-6f);
        assert(fabsf(height.height_above_takeoff_m - 1.0f) < 1e-6f);
        assert(fabsf(hold.controller.core.height_target_m - target - 0.03f) < 1e-6f);
    }
    assert(!reference.active);
}

static void test_reference_contract(void)
{
    HeightReference r = {0};
    float height = -1;
    assert(height_reference_step(&r, 1000000, &height) == -1 && height == -1);
    assert(height_reference_start(NULL, 1, 1.1f, 0.2f, 1000000) == -1);
    assert(height_reference_start(&r, 1, 1.1f, 0.2f, 1000000) == 0);
    const float bad[] = {NAN, INFINITY, -1, 0};
    for (unsigned i = 0; i < sizeof(bad) / sizeof(*bad); ++i) {
        const HeightReference before = r;
        assert(height_reference_start(&r, 1, 1.1f, bad[i], 1000000) == -1);
        assert(memcmp(&r, &before, sizeof(r)) == 0);
    }
    assert(height_reference_start(&r, 1, 0.9f, 0.2f, 1000000) == -1);
    assert(height_reference_start(&r, 0.079f, 1, 0.2f, 1000000) == -1);
    assert(height_reference_start(&r, 1, 5.801f, 0.2f, 1000000) == -1);
    assert(height_reference_step(&r, 1020000, &height) == 0);
    assert(fabsf(height - 1.004f) < 2e-7f);
    assert(height_reference_start(&r, height, 1.2f, 0.1f, 1020000) == 0);
    assert(height_reference_step(&r, 1020000, &height) == 0);
    assert(fabsf(height - 1.004f) < 2e-7f);
    assert(height_reference_step(&r, 1040000, &height) == 0);
    assert(fabsf(height - 1.006f) < 2e-7f);
    height_reference_cancel(&r);
    const float canceled = height;
    assert(height_reference_step(&r, 1060000, &height) == 0 && height == canceled);
    assert(height_reference_start(&r, height, 1.2f, 0.1f, 1059999) == -1);
    assert(height_reference_start(&r, height, 1.2f, 0.1f, 1060000) == 0);
    height = -1;
    assert(height_reference_step(&r, 1059999, &height) == -1);
    assert(!r.active && height == -1);
    height_reference_reset(&r);
    assert(!r.initialized && !r.active);
}

int main(void)
{
    test_climb_reference_and_control();
    test_reference_contract();
    test_task_takeoff_relative_reference();
    puts("task-owned height reference and unchanged XY anchor PASS");
    return 0;
}
