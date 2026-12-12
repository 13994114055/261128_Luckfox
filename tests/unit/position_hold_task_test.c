#include "position_hold_task.h"
#include "flight_runtime.h"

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

static void test_horizontal_feedback_keeps_height(void)
{
    TestIo still = {0};
    still.snapshot.flow.flow_delta_us = 20000;
    still.snapshot.flow.distance_mm = 1000;
    still.snapshot.flow.flow_quality = 120;
    still.snapshot.flow.range_quality = 255;
    still.snapshot.flow.flow_valid = still.snapshot.flow.range_valid = 1;
    still.snapshot.flight.attitude_valid = still.snapshot.flight.gyro_valid = 1;
    TestIo moving = still;
    PositionHoldTask a, b;
    position_hold_task_init(&a);
    position_hold_task_init(&b);
    FlightRuntime runtime_a = {
        .sensor_context = &still, .read_snapshot = read_snapshot,
        .task = position_hold_task_bind(&a),
        .control_context = &still, .send_control = send_control,
    };
    FlightRuntime runtime_b = runtime_a;
    runtime_b.sensor_context = runtime_b.control_context = &moving;
    runtime_b.task = position_hold_task_bind(&b);
    MissionStepOutput out_a, out_b;
    for (unsigned i = 0; i < 20; ++i) {
        const uint64_t now = 1000000 + i * 20000;
        /* Only horizontal observations differ, not measured height/attitude.
         * This is disturbance correction, not a new flat-flight mission. */
        if (i) moving.snapshot.flow.flow_rate_y_rad_s = 0.1f;
        assert(flight_runtime_step(&runtime_a, now, &out_a) == 0);
        assert(flight_runtime_step(&runtime_b, now, &out_b) == 0);
        assert(still.sent.thrust_n == moving.sent.thrust_n);
        assert(a.controller.core.height_target_m == 1.0f);
        assert(b.controller.core.height_target_m == 1.0f);
        assert(a.controller.core.altitude.integral_m_s2 == b.controller.core.altitude.integral_m_s2);
        if (i) assert(still.sent.pitch_target_rad != moving.sent.pitch_target_rad);
    }
}

static void test_task_owned_horizontal_targets(void)
{
    TestIo io = {0}, still;
    io.snapshot.flow.flow_delta_us = 20000;
    io.snapshot.flow.distance_mm = 1000;
    io.snapshot.flow.flow_quality = 120;
    io.snapshot.flow.range_quality = 255;
    io.snapshot.flow.flow_valid = io.snapshot.flow.range_valid = 1;
    io.snapshot.flight.attitude_valid = io.snapshot.flight.gyro_valid = 1;
    still = io;
    PositionHoldTask hold, baseline;
    position_hold_task_init(&hold);
    position_hold_task_init(&baseline);
    FlightRuntime runtime = {
        .sensor_context = &io, .read_snapshot = read_snapshot,
        .task = position_hold_task_bind(&hold),
        .control_context = &io, .send_control = send_control,
    };
    FlightRuntime reference = runtime;
    reference.sensor_context = reference.control_context = &still;
    reference.task = position_hold_task_bind(&baseline);
    MissionStepOutput output, reference_output;
    for (unsigned i = 0; i < 25; ++i) {
        if (i == 1 || i == 10 || i == 20) {
            HorizontalTarget target = {
                .mode = i == 1 ? HORIZONTAL_TARGET_POSITION : HORIZONTAL_TARGET_VELOCITY,
                .north = i == 20 ? 0 : 0.1f,
            };
            /* External caller chooses goal/mode, not the control wrapper. */
            assert(position_hold_controller_set_horizontal_target(&hold.controller, target) == 0);
        }
        const uint64_t now = 1000000 + (uint64_t)i * 20000;
        assert(flight_runtime_step(&runtime, now, &output) == 0);
        assert(flight_runtime_step(&reference, now, &reference_output) == 0);
        assert(output.control_valid && io.sent.roll_pitch_mode == CONTROL_ROLL_PITCH_ANGLE);
        assert(io.sent.thrust_n == still.sent.thrust_n);
        assert(hold.controller.core.height_target_m == baseline.controller.core.height_target_m);
        assert(memcmp(&hold.controller.core.altitude, &baseline.controller.core.altitude,
                      sizeof(hold.controller.core.altitude)) == 0);
        if (i > 0 && i < 20) assert(io.sent.pitch_target_rad > still.sent.pitch_target_rad);
    }
}

static void assert_entry_wait(PositionHoldTask *hold, SensorSnapshot *snapshot,
                               uint64_t now_us)
{
    PositionHoldController before = hold->controller;
    const SensorSnapshot source = *snapshot;
    assert(!position_hold_controller_entry_ready(snapshot, now_us));
    assert(memcmp(snapshot, &source, sizeof(source)) == 0);
    MissionTask task = position_hold_task_bind(hold);
    MissionStepOutput output;
    memset(&output, 0xa5, sizeof(output));
    assert(mission_task_step(&task, snapshot, now_us, &output) == 0);
    assert(output.state == MISSION_STATE_IDLE && output.waiting_for_position_entry);
    assert(!output.control_valid && !output.control.valid && !output.fault_code);
    assert(!output.control.thrust_valid && !output.control.arm_valid);
    assert(!output.request_position_hold && !output.request_landing);
    assert(memcmp(&before, &hold->controller, sizeof(before)) == 0);
    assert(hold->wait_for_entry);
}

static void test_once_only_entry_wait(void)
{
    const uint64_t now = 1000000;
    const SensorSnapshot valid = {
        .timestamp_us = now,
        .flow = {.timestamp_us = now, .range_timestamp_us = now,
            .distance_mm = 100, .flow_delta_us = 20000,
            .range_quality = 255, .flow_quality = 120,
            .range_valid = 1, .flow_valid = 1},
        .flight = {.attitude_valid = 1, .gyro_valid = 1,
            .attitude_timestamp_us = now, .gyro_timestamp_us = now},
    };
    PositionHoldTask hold;
    position_hold_task_init(&hold);
    assert(position_hold_controller_set_takeoff_reference(&hold.controller, 0.03f) == 0);
    assert(position_hold_task_wait_for_entry(NULL) == -1);
    assert(position_hold_task_wait_for_entry(&hold) == 0);
    SensorSnapshot s = valid;
    s.flow.distance_mm = 30;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flow.range_valid = 0;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flow.flow_valid = 0;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flow.timestamp_us = s.flow.range_timestamp_us = 0;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flow.flow_quality = 89;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flow.range_quality = 0;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flow.timestamp_us = now + 1; /* Same ms is still future. */
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flow.range_timestamp_us = now - 100001;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flight.gyro_valid = 0;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flight.gyro_rad_s[0] = NAN;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flight.gyro_history_count = FLIGHT_GYRO_HISTORY_MAX + 1;
    assert_entry_wait(&hold, &s, now);
    s = valid; s.flight.roll_deg = 31;
    assert_entry_wait(&hold, &s, now);
    assert(!position_hold_controller_entry_ready(NULL, now));
    assert(!position_hold_controller_entry_ready(&valid, 0));
    assert(position_hold_controller_entry_ready(&valid, now));
    MissionTask task = position_hold_task_bind(&hold);
    MissionStepOutput output;
    assert(mission_task_step(&task, &valid, now, &output) == 0);
    assert(!output.waiting_for_position_entry && output.control_valid);
    assert(output.control.thrust_valid && output.request_position_hold);
    assert(hold.controller.core.active && !hold.controller.core.horizontal_latched);
    assert(!hold.wait_for_entry && position_hold_task_wait_for_entry(&hold) == -1);
    assert(hold.controller.takeoff_clearance_m == 0.03f);
    const uint64_t engaged = hold.controller.core.engaged_ms;
    s = valid; s.flight.gyro_valid = 0;
    assert(mission_task_step(&task, &s, now + 20000, &output) == -2);
    assert(output.state == MISSION_STATE_FAILED && !output.waiting_for_position_entry);
    assert(!output.control_valid); /* An active failure is never a new ground wait. */
    assert(hold.controller.core.engaged_ms == engaged && hold.controller.core.active);
}

int main(void)
{
    test_horizontal_feedback_keeps_height();
    test_task_owned_horizontal_targets();
    test_once_only_entry_wait();
    TestIo io;
    memset(&io, 0, sizeof(io));
    io.snapshot.flow.flow_delta_us = 20000;
    io.snapshot.flow.distance_mm = 1000;
    io.snapshot.flow.flow_quality = 120;
    io.snapshot.flow.range_quality = 255;
    io.snapshot.flow.flow_valid = 1;
    io.snapshot.flow.range_valid = 1;
    io.snapshot.flight.attitude_valid = 1;
    io.snapshot.flight.gyro_valid = 1;

    PositionHoldTask hold;
    position_hold_task_init(&hold);
    MissionTask task = position_hold_task_bind(&hold);

    FlightRuntime runtime;
    memset(&runtime, 0, sizeof(runtime));
    runtime.sensor_context = &io;
    runtime.read_snapshot = read_snapshot;
    runtime.task = task;
    runtime.control_context = &io;
    runtime.send_control = send_control;

    MissionStepOutput output;
    /* Current standard-MSP diagnostics do not authorize control gyro use.
     * Plausible rate numbers must not substitute for the validity flag. */
    io.snapshot.flight.gyro_valid = 0;
    io.snapshot.flight.gyro_rad_s[0] = 0.01f;
    memset(&output, 0xa5, sizeof(output));
    assert(flight_runtime_step(&runtime, 900000, &output) == -3);
    assert(io.read_count == 1 && io.send_count == 0);
    assert(output.state == MISSION_STATE_FAILED);
    assert(!output.control_valid && !output.control.valid);
    assert(!output.control.thrust_valid);

    position_hold_task_init(&hold);
    io.read_count = 0;
    io.snapshot.flight.gyro_rad_s[0] = 0;
    io.snapshot.flight.gyro_valid = 1; /* mock-only positive control */
    assert(flight_runtime_step(&runtime, 1000000, &output) == 0);
    assert(io.read_count == 1 && io.send_count == 1);
    assert(output.state == MISSION_STATE_RUNNING);
    assert(output.request_position_hold == 1);
    assert(output.control_valid == 1 && output.control.valid == 1);
    assert(output.control.thrust_valid == 1);
    assert(io.sent.timestamp_us == 1000000);
    assert(io.sent.valid == 1 && io.sent.thrust_valid == 1);

    /* The task can feed its future trajectory into the existing height loop,
     * without reinitializing the position anchor or duplicating a PID. */
    const float initial_thrust = io.sent.thrust_n;
    const float anchor = hold.controller.core.position_north_m;
    assert(position_hold_controller_set_height_target(&hold.controller, 1.1f) == 0);
    assert(flight_runtime_step(&runtime, 1020000, &output) == 0);
    assert(io.sent.thrust_n > initial_thrust);
    assert(hold.controller.core.height_target_m == 1.1f);
    assert(hold.controller.core.position_north_m == anchor);
    const unsigned sends_after_climb = io.send_count;

    /* Losing gyro validity after a successful step must not resend the old
     * intent, even when the caller reuses the same output object. */
    io.snapshot.flight.gyro_valid = 0;
    assert(flight_runtime_step(&runtime, 1040000, &output) == -3);
    assert(io.read_count == 3 && io.send_count == sends_after_climb);
    assert(output.state == MISSION_STATE_FAILED);
    assert(!output.control_valid && !output.control.valid);
    assert(!output.control.thrust_valid);

    /* Fresh packet time must not hide an expired independent gyro source. */
    position_hold_task_init(&hold);
    io.snapshot.flight.gyro_valid = 1;
    io.gyro_age_us = 0;
    assert(flight_runtime_step(&runtime, 2000000, &output) == 0);
    const unsigned sends_before_stale = io.send_count;
    io.gyro_age_us = 150001;
    assert(flight_runtime_step(&runtime, 2020000, &output) == -3);
    assert(io.send_count == sends_before_stale);
    assert(!output.control_valid && !output.control.valid);
    assert(!output.control.thrust_valid);

    /* Rejected references must not mutate the live target. */
    io.gyro_age_us = 0;
    assert(position_hold_controller_set_height_target(NULL, 1.0f) == -1);
    for (unsigned i = 0; i < 5; ++i) {
        const float invalid[] = {NAN, INFINITY, -1.0f, 0.079f, 5.801f};
        const float before = hold.controller.core.height_target_m;
        assert(position_hold_controller_set_height_target(&hold.controller, invalid[i]) == -1);
        assert(hold.controller.core.height_target_m == before);
    }
    assert(position_hold_controller_set_height_target(&hold.controller, 0.08f) == 0);
    assert(position_hold_controller_set_height_target(&hold.controller, 5.8f) == 0);
    position_hold_controller_request_landing(&hold.controller, 2040000, "test");
    const float landing_target = hold.controller.core.height_target_m;
    assert(position_hold_controller_set_height_target(&hold.controller, 1.0f) == -1);
    assert(hold.controller.core.height_target_m == landing_target);
    position_hold_task_init(&hold);
    assert(position_hold_controller_set_height_target(&hold.controller, 1.0f) == -1);

    puts("position-hold MissionTask to FlightRuntime control path PASS");
    return 0;
}
