#include "altitude_controller.h"
#include "position_hold_adapter.h"
#include "flight_runtime.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static SensorSnapshot sample(uint64_t now)
{
    SensorSnapshot s = {0};
    s.flight.attitude_valid = 1;
    s.flight.attitude_timestamp_us = now;
    s.flow.range_timestamp_us = now;
    s.flow.range_valid = 1;
    s.flow.range_quality = 255;
    s.flow.distance_mm = 1030;
    /* Deliberately unusable XY inputs must never be inspected by Z. */
    s.flight.gyro_valid = 0;
    s.flight.gyro_timestamp_us = 0;
    s.flight.gyro_rad_s[0] = NAN;
    s.flight.gyro_history_count = (size_t)-1;
    s.flight.yaw_deg = NAN;
    s.flow.flow_valid = 0;
    s.flow.flow_quality = 0;
    s.flow.flow_rate_x_rad_s = NAN;
    s.flow.flow_rate_y_rad_s = INFINITY;
    return s;
}

static void init(AltitudeController *c)
{
    altitude_controller_reset(c);
    assert(altitude_controller_set_takeoff_reference(c, 0.03f) == 0);
}

static void test_independent_height_and_terrain(void)
{
    AltitudeController c;
    AltitudeControlOutput z;
    init(&c);
    SensorSnapshot s = sample(1000000);
    const SensorSnapshot unchanged = s;
    assert(altitude_controller_step(&c, &s, 1000000, &z) == 0);
    assert(memcmp(&s, &unchanged, sizeof(s)) == 0);
    assert(fabsf(c.vertical.altitude_m - c.takeoff_clearance_m - 1) < 1e-6f);
    const float hover = z.thrust_n;
    for (unsigned i = 1; i <= 70; ++i) {
        const uint64_t now = 1000000 + (uint64_t)i * 20000;
        s = sample(now);
        s.flow.distance_mm = i <= 35 ? 730 : 1030;
        assert(altitude_controller_step(&c, &s, now, &z) == 0);
        assert(z.valid && z.timestamp_us == now);
        assert(fabsf(c.vertical.altitude_m - c.takeoff_clearance_m - 1) < 1e-6f);
        assert(fabsf(c.target_height_m - c.takeoff_clearance_m - 1) < 1e-6f);
        assert(fabsf(z.thrust_n - hover) < 1e-6f);
        if (i == 35) assert(fabsf(c.vertical.ground_m - 0.3f) < 1e-6f);
    }
    assert(c.vertical.terrain_changes == 2);
    assert(altitude_controller_set_height_target(&c, 1.1f) == 0);
    s = sample(2420000);
    assert(altitude_controller_step(&c, &s, 2420000, &z) == 0);
    assert(z.thrust_n > hover);
    /* Z still needs real roll/pitch: compensate measured tilt, not target. */
    AltitudeController level = c;
    AltitudeControlOutput level_z;
    for (unsigned i = 1; i <= 20; ++i) {
        const uint64_t now = 2420000 + (uint64_t)i * 20000;
        s = sample(now);
        assert(altitude_controller_step(&level, &s, now, &level_z) == 0);
        s.flight.roll_deg = 10;
        s.flow.distance_mm = 1046; /* near identical tilt-corrected height */
        assert(altitude_controller_step(&c, &s, now, &z) == 0);
    }
    assert(z.thrust_n > level_z.thrust_n);
}

static void test_entry_and_faults(void)
{
    AltitudeController c;
    AltitudeControlOutput z = {.valid = 1};
    SensorSnapshot s = sample(1000000);
    altitude_controller_reset(&c);
    assert(altitude_controller_step(&c, &s, 1000000, &z) == -1 && !z.valid);
    const float invalid[] = {NAN, INFINITY, -1, 5.81f};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(*invalid); ++i)
        assert(altitude_controller_set_takeoff_reference(&c, invalid[i]) == -1);
    assert(altitude_controller_set_height_target(&c, 1) == -1);
    init(&c);
    assert(altitude_controller_set_takeoff_reference(&c, 0.03f) == -1);
    assert(altitude_controller_step(&c, &s, 1000000, &z) == 0);
    assert(altitude_controller_set_takeoff_reference(&c, 0.04f) == -1);
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(*invalid); ++i) {
        const float before = c.target_height_m;
        assert(altitude_controller_set_height_target(&c, invalid[i]) == -1);
        assert(c.target_height_m == before);
    }
    assert(altitude_controller_set_height_target(&c, 0) == -1); /* below legacy minimum */
    for (unsigned fault = 0; fault < 13; ++fault) {
        AltitudeController entry;
        init(&entry);
        SensorSnapshot bad = sample(1000000);
        switch (fault) {
        case 0: bad.flight.attitude_valid = 0; break;
        case 1: bad.flight.attitude_timestamp_us = 0; break;
        case 2: bad.flight.attitude_timestamp_us = 799999; break;
        case 3: bad.flight.attitude_timestamp_us = 1000001; break;
        case 4: bad.flight.roll_deg = NAN; break;
        case 5: bad.flight.pitch_deg = 26; break;
        case 6: bad.flow.range_valid = 0; break;
        case 7: bad.flow.range_quality = 0; break;
        case 8: bad.flow.distance_mm = 79; break;
        case 9: bad.flow.distance_mm = 6001; break;
        case 10: bad.flow.range_timestamp_us = 899999; break;
        case 11: bad.flow.range_timestamp_us = 1000001; break;
        case 12: bad.flow.range_timestamp_us = 0; break;
        }
        z.valid = 1;
        assert(altitude_controller_step(&entry, &bad, 1000000, &z) == -1);
        assert(!z.valid && z.thrust_n == 0 && !entry.active);
    }
    s = sample(1100001);
    assert(altitude_controller_step(&c, &s, 1100001, &z) == -1 && !z.valid);
    s = sample(999999);
    assert(altitude_controller_step(&c, &s, 999999, &z) == -1 && !z.valid);

    init(&c);
    s = sample(2000000);
    assert(altitude_controller_step(&c, &s, 2000000, &z) == 0);
    const float hover = z.thrust_n;
    assert(altitude_controller_set_height_target(&c, 1.1f) == 0);
    for (unsigned i = 1; i <= 51; ++i) {
        const uint64_t now = 2000000 + (uint64_t)i * 20000;
        s = sample(now);
        s.flow.range_valid = 0;
        const int rc = altitude_controller_step(&c, &s, now, &z);
        if (i <= 50) {
            assert(rc == 0 && z.valid && c.predicting);
            assert(z.thrust_n <= hover); /* rejected range cannot cause climb kick */
            assert(c.feedback.integral_m_s2 == 0);
        } else {
            assert(rc == -1 && !z.valid);
            assert(c.vertical.mode == VERTICAL_UNCERTAIN);
            assert(altitude_controller_set_height_target(&c, 1.2f) == -1);
        }
    }
    altitude_controller_reset(&c);
    assert(!c.active && !c.reference_set);
}

static ControlIntent attitude(uint64_t now)
{
    return (ControlIntent){
        .timestamp_us = now, .valid = 1, .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE,
        .roll_target_rad = 0.05f, .pitch_target_rad = -0.1f, .yaw_rate_rad_s = 0.2f,
    };
}

static void test_timing_and_range_deduplication(void)
{
    AltitudeController c;
    AltitudeControlOutput z;
    init(&c);
    SensorSnapshot s = sample(1000000);
    s.flight.attitude_timestamp_us = 800000; /* exact admitted boundary */
    s.flow.range_timestamp_us = 900000;
    assert(altitude_controller_step(&c, &s, 1000000, &z) == 0);
    assert(altitude_controller_set_height_target(&c, 1.1f) == 0);
    s = sample(1020000);
    assert(altitude_controller_step(&c, &s, 1020000, &z) == 0);
    const float integral = c.feedback.integral_m_s2;
    assert(integral > 0);
    /* No new range: no repeated integral update at faster control cadence. */
    s.flight.attitude_timestamp_us = 1027000;
    assert(altitude_controller_step(&c, &s, 1027000, &z) == 0);
    assert(c.feedback.integral_m_s2 == integral);
    const float thrust = z.thrust_n;
    assert(altitude_controller_step(&c, &s, 1027000, &z) == 0);
    assert(c.feedback.integral_m_s2 == integral && z.thrust_n == thrust);
}

static void test_composition(void)
{
    AltitudeController c;
    AltitudeControlOutput z;
    ControlIntent out;
    init(&c);
    SensorSnapshot s = sample(1000000);
    assert(altitude_controller_step(&c, &s, 1000000, &z) == 0);
    ControlIntent xy = attitude(1000000);
    const AltitudeController before = c;
    assert(altitude_control_compose(&z, &xy, 1000000, &out) == 0);
    assert(out.valid && out.thrust_valid && out.thrust_n == z.thrust_n);
    assert(out.roll_target_rad == xy.roll_target_rad && out.pitch_target_rad == xy.pitch_target_rad);
    assert(out.yaw_rate_rad_s == xy.yaw_rate_rad_s && out.yaw == xy.yaw_rate_rad_s);
    assert(!out.arm_valid && !out.throttle_us_valid);
    xy.pitch_target_rad = 0.1f;
    assert(altitude_control_compose(&z, &xy, 1000000, &out) == 0);
    assert(memcmp(&c, &before, sizeof(c)) == 0);
    assert(out.thrust_n == z.thrust_n && out.pitch_target_rad == 0.1f);
    assert(altitude_controller_set_height_target(&c, 1.1f) == 0);
    s = sample(1020000);
    const float hover = z.thrust_n;
    assert(altitude_controller_step(&c, &s, 1020000, &z) == 0);
    xy.timestamp_us = 1020000;
    assert(altitude_control_compose(&z, &xy, 1020000, &out) == 0);
    assert(out.thrust_n > hover && out.pitch_target_rad == 0.1f);
    for (unsigned fault = 0; fault < 14; ++fault) {
        ControlIntent bad = xy;
        AltitudeControlOutput bad_z = z;
        switch (fault) {
        case 0: bad.valid = 0; break;
        case 1: --bad.timestamp_us; break;
        case 2: --bad_z.timestamp_us; break;
        case 3: bad.roll_pitch_mode = CONTROL_ROLL_PITCH_RATE; break;
        case 4: bad.arm_valid = 1; break;
        case 5: bad.thrust_valid = 1; break;
        case 6: bad.throttle_us_valid = 1; break;
        case 7: bad.roll_target_rad = NAN; break;
        case 8: bad.pitch_target_rad = 0.2f; break;
        case 9: bad.yaw_rate_rad_s = 0.51f; break;
        case 10: bad_z.valid = 0; break;
        case 11: bad_z.thrust_n = INFINITY; break;
        case 12: bad_z.thrust_n = -1; break;
        case 13: bad.roll_rate_rad_s = 0.1f; break;
        }
        assert(altitude_control_compose(&bad_z, &bad, 1020000, &out) == -1);
        assert(!out.valid && !out.thrust_valid && !out.arm_valid);
    }
    assert(altitude_control_compose(&z, &xy, 1020000, &xy) == -1);
}

static void test_legacy_healthy_equivalence(void)
{
    AltitudeController z;
    PositionHoldController combined;
    AltitudeControlOutput zout;
    ControlIntent combined_out;
    init(&z);
    position_hold_controller_reset(&combined);
    assert(position_hold_controller_set_takeoff_reference(&combined, 0.03f) == 0);
    for (unsigned i = 0; i < 90; ++i) {
        const uint64_t now = 1000000 + (uint64_t)i * 20000;
        SensorSnapshot s = sample(now);
        s.flight.gyro_valid = 1;
        s.flight.gyro_timestamp_us = now;
        s.flight.gyro_history_count = 0;
        s.flight.gyro_rad_s[0] = s.flight.yaw_deg = 0;
        s.flow.timestamp_us = now;
        s.flow.flow_valid = 1;
        s.flow.flow_quality = 120;
        s.flow.flow_rate_x_rad_s = s.flow.flow_rate_y_rad_s = 0;
        s.flow.flow_delta_us = 20000;
        if (i == 10) {
            assert(altitude_controller_set_height_target(&z, 1.1f) == 0);
            assert(position_hold_controller_set_takeoff_height_target(&combined, 1.1f) == 0);
        }
        if (i > 30 && i <= 65) s.flow.distance_mm = 730;
        assert(altitude_controller_step(&z, &s, now, &zout) == 0);
        assert(position_hold_controller_step(&combined, &s, now, &combined_out) == 0);
        assert(fabsf(zout.thrust_n - combined_out.thrust_n) < 1e-6f);
        assert(z.vertical.altitude_m == combined.core.vertical.altitude_m);
        assert(z.feedback.integral_m_s2 == combined.core.altitude.integral_m_s2);
    }
    /* Do not weaken the legacy XY admission to make standalone Z work. */
    SensorSnapshot bad_xy = sample(2800000);
    assert(position_hold_controller_step(&combined, &bad_xy, 2800000, &combined_out) == -1);
    assert(altitude_controller_step(&z, &bad_xy, 2800000, &zout) == 0);
}

typedef struct {
    AltitudeController altitude;
    float pitch_target_rad;
    ControlIntent sent;
    unsigned sends;
} TaskFixture;

static int task_step(void *context, const SensorSnapshot *snapshot,
                      uint64_t now, MissionStepOutput *out)
{
    TaskFixture *task = context;
    AltitudeControlOutput z;
    ControlIntent xy = attitude(now);
    xy.pitch_target_rad = task->pitch_target_rad;
    if (altitude_controller_step(&task->altitude, snapshot, now, &z) ||
        altitude_control_compose(&z, &xy, now, &out->control)) return -1;
    out->state = MISSION_STATE_RUNNING;
    out->control_valid = 1;
    return 0;
}

static int read_sample(void *context, SensorSnapshot *snapshot, uint64_t now)
{
    (void)context;
    *snapshot = sample(now);
    return 0;
}

static int record_control(void *context, const ControlIntent *control)
{
    TaskFixture *task = context;
    task->sent = *control;
    ++task->sends;
    return 0;
}

static void test_runtime_composition(void)
{
    TaskFixture task = {.pitch_target_rad = 0.03f};
    init(&task.altitude);
    FlightRuntime runtime = {
        .read_snapshot = read_sample,
        .task = {.name = "test_altitude", .context = &task, .step = task_step},
        .control_context = &task, .send_control = record_control,
    };
    MissionStepOutput out;
    assert(flight_runtime_step(&runtime, 1000000, &out) == 0);
    assert(task.sends == 1 && task.sent.pitch_target_rad == 0.03f);
    const float hover = task.sent.thrust_n;
    assert(altitude_controller_set_height_target(&task.altitude, 1.1f) == 0);
    assert(flight_runtime_step(&runtime, 1020000, &out) == 0);
    assert(task.sent.thrust_n > hover && task.sent.pitch_target_rad == 0.03f);
    const float integral = task.altitude.feedback.integral_m_s2;
    task.pitch_target_rad = -0.04f; /* Task selects direction, not Z. */
    assert(flight_runtime_step(&runtime, 1040000, &out) == 0);
    assert(task.sent.pitch_target_rad == -0.04f);
    assert(task.altitude.feedback.integral_m_s2 > integral); /* no reset */
    assert(!task.sent.arm_valid && !task.sent.throttle_us_valid);
}

int main(void)
{
    test_independent_height_and_terrain();
    test_entry_and_faults();
    test_composition();
    test_timing_and_range_deduplication();
    test_legacy_healthy_equivalence();
    test_runtime_composition();
    puts("independent altitude admission and explicit attitude/thrust composition PASS");
    return 0;
}
