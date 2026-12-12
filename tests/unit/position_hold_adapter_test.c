#include "position_hold_adapter.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static SensorSnapshot snapshot(uint64_t now_us)
{
    SensorSnapshot s;
    memset(&s, 0, sizeof(s));
    s.timestamp_us = now_us;
    s.flow.timestamp_us = now_us;
    s.flow.range_timestamp_us = now_us;
    s.flow.flow_delta_us = 20000;
    s.flow.distance_mm = 1000;
    s.flow.flow_quality = 120;
    s.flow.range_quality = 255;
    s.flow.flow_valid = 1;
    s.flow.range_valid = 1;
    s.flight.timestamp_us = now_us;
    s.flight.attitude_timestamp_us = now_us;
    s.flight.gyro_timestamp_us = now_us;
    s.flight.attitude_valid = 1;
    s.flight.gyro_valid = 1;
    return s;
}

static void assert_flow_velocity(float flow_x_cm_s_at_1m,
                                 float flow_y_cm_s_at_1m,
                                 int distance_mm,
                                 float expected_forward_m_s,
                                 float expected_left_m_s)
{
    Mtf02Sample flow;
    memset(&flow, 0, sizeof(flow));
    flow.received_ms = 1000;
    flow.range_received_ms = 1000;
    flow.flow_rate_x_rad_s = flow_x_cm_s_at_1m * 0.01f;
    flow.flow_rate_y_rad_s = flow_y_cm_s_at_1m * 0.01f;
    flow.distance_mm = distance_mm;
    flow.flow_quality = 120;
    flow.range_quality = 255;
    flow.valid = 1;
    flow.range_valid = 1;

    MspClient fc;
    memset(&fc, 0, sizeof(fc));
    fc.last_attitude_ms = 1000;
    fc.last_imu_ms = 1000;
    fc.attitude_valid = 1;
    fc.imu_valid = 1;

    HoldPrefilter pre;
    position_hold_prefilter_reset(&pre);
    position_hold_prefilter_observe(&pre, &flow, 1000, &fc,
                                    MTF02_CONFIGURED_ALIGNMENT, 0.0f, 0.0f, 0.0f);
    assert(pre.flow_initialized);
    assert(fabsf(pre.matched_velocity_m_s[0] - expected_forward_m_s) < 1e-5f);
    /* At zero yaw, body-left is negative earth-east. */
    assert(fabsf(pre.matched_velocity_m_s[1] + expected_left_m_s) < 1e-5f);
}

static void test_calibrated_flow_axes(void)
{
    assert_flow_velocity(0.0f, 100.0f, 500, 0.5f, 0.0f);    /* forward */
    assert_flow_velocity(0.0f, -100.0f, 500, -0.5f, 0.0f);  /* backward */
    assert_flow_velocity(100.0f, 0.0f, 1500, 0.0f, 1.5f);   /* left */
    assert_flow_velocity(-100.0f, 0.0f, 1500, 0.0f, -1.5f); /* right */
}

static void assert_rotation_compensation(float roll_rate, float pitch_rate,
                                          float height, float forward, float left)
{
    Mtf02Sample flow = {0};
    flow.received_ms = flow.range_received_ms = 1000;
    flow.flow_delta_ms = 20;
    flow.distance_mm = (int)(height * 1000);
    flow.flow_quality = 120;
    flow.range_quality = 255;
    flow.valid = flow.range_valid = 1;
    /* Synthetic inverse of the documented current alignment X'=X,Y'=-Y.
     * These signs are a software contract, not a measured hardware result. */
    flow.flow_rate_x_rad_s = roll_rate + left / height;
    flow.flow_rate_y_rad_s = -pitch_rate + forward / height;
    MspClient fc = {0};
    fc.attitude_valid = fc.imu_valid = 1;
    fc.last_attitude_ms = fc.last_imu_ms = 1000;
    fc.rates_rad_s[0] = roll_rate;
    fc.rates_rad_s[1] = pitch_rate;
    HoldPrefilter pre;
    position_hold_prefilter_reset(&pre);
    position_hold_prefilter_observe(&pre, &flow, 1000, &fc,
                                    MTF02_CONFIGURED_ALIGNMENT, 0, 0.0f, 0.0f);
    assert(pre.flow_initialized && pre.flow_pair_rejected == 0);
    assert(fabsf(pre.matched_velocity_m_s[0] - forward) < 1e-6f);
    assert(fabsf(pre.matched_velocity_m_s[1] + left) < 1e-6f);
}

static void test_rotation_compensation_contract(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        assert_rotation_compensation(sign * 0.4f, 0, 1, 0, 0);
        assert_rotation_compensation(0, sign * 0.3f, 1, 0, 0);
        assert_rotation_compensation(sign * 0.4f, sign * -0.3f, 0.5f, 0, 0);
        assert_rotation_compensation(sign * 0.4f, sign * -0.3f,
                                      0.5f, sign * 0.2f, sign * -0.1f);
    }

    Mtf02Sample flow = {0};
    flow.received_ms = flow.range_received_ms = 1000;
    flow.received_us = 1000500;
    flow.flow_delta_ms = 20;
    flow.flow_delta_us = 20500;
    flow.distance_mm = 1000;
    flow.flow_quality = 120;
    flow.range_quality = 255;
    flow.valid = flow.range_valid = 1;
    MspClient fc = {0};
    fc.attitude_valid = fc.imu_valid = 1;
    fc.last_attitude_ms = fc.last_imu_ms = 1000;
    fc.rates_rad_s[0] = 0.7f;
    fc.rates_rad_s[1] = 0.9f; /* Latest sample is not the interval average. */
    fc.gyro_history_count = 4;
    for (unsigned i = 0; i < 4; ++i) {
        const double t = 938.0 + 10 * i;
        fc.gyro_history[i].time_ms = t;
        fc.gyro_history[i].rates[0] = (float)(0.2 + 0.01 * (t - 950));
        fc.gyro_history[i].rates[1] = (float)(-0.1 + 0.02 * (t - 950));
    }
    /* Fixed 37ms assumption: [943,963.5]ms, midpoint 953.25ms.
     * The average of a linear ramp equals its midpoint, independently of
     * the interpolation/integration implementation being tested. */
    flow.flow_rate_x_rad_s = 0.2325f;
    flow.flow_rate_y_rad_s = 0.035f;
    HoldPrefilter pre;
    position_hold_prefilter_reset(&pre);
    position_hold_prefilter_observe(&pre, &flow, 1000, &fc,
                                    MTF02_CONFIGURED_ALIGNMENT, 0, 0.0f, 0.0f);
    assert(pre.flow_initialized && pre.flow_pair_rejected == 0);
    assert(fabsf(pre.matched_gyro_rad_s[0] - 0.2325f) < 1e-6f);
    assert(fabsf(pre.matched_gyro_rad_s[1] + 0.035f) < 1e-6f);
    assert(fabsf(pre.matched_velocity_m_s[0]) < 1e-6f);
    assert(fabsf(pre.matched_velocity_m_s[1]) < 1e-6f);

    /* Characterize the unsafe-for-dynamics shortcut rather than certify it:
     * the same pure-rotation flow paired with the latest gyro invents motion. */
    fc.gyro_history_count = 0;
    position_hold_prefilter_reset(&pre);
    position_hold_prefilter_observe(&pre, &flow, 1000, &fc,
                                    MTF02_CONFIGURED_ALIGNMENT, 0, 0.0f, 0.0f);
    assert(pre.flow_initialized);
    assert(fabsf(pre.matched_velocity_m_s[0] - 0.935f) < 1e-6f);
    assert(fabsf(pre.matched_velocity_m_s[1] - 0.4675f) < 1e-6f);
    fc.gyro_history_count = 4;

    /* No extrapolation or latest-value fallback when history is present. */
    const MspClient good = fc;
    for (unsigned fault = 0; fault < 4; ++fault) {
        fc = good;
        switch (fault) {
        case 0: fc.gyro_history[0].time_ms = 944; break; /* no start */
        case 1: fc.gyro_history[3].time_ms = 963; break; /* no end */
        case 2: fc.gyro_history[2].time_ms = 948; break; /* duplicate */
        case 3: fc.gyro_history[1].rates[0] = NAN; break;
        }
        position_hold_prefilter_reset(&pre);
        position_hold_prefilter_observe(&pre, &flow, 1000, &fc,
                                        MTF02_CONFIGURED_ALIGNMENT, 0, 0.0f, 0.0f);
        assert(!pre.flow_initialized && pre.flow_pair_rejected == 1);
    }
}

static void test_control_gyro_admission(void)
{
    const uint64_t now = 3000000;
    PositionHoldController controller;
    ControlIntent intent;
    /* Establish an output first: rejection must clear a reused intent. */
    for (unsigned fault = 0; fault < 13; ++fault) {
        position_hold_controller_reset(&controller);
        SensorSnapshot s = snapshot(now);
        assert(position_hold_controller_step(&controller, &s, now, &intent) == 0);
        assert(intent.valid && intent.thrust_valid);
        switch (fault) {
        case 0: s.flight.gyro_valid = 0; break;
        case 1: s.flight.gyro_timestamp_us = 0; break;
        case 2: s.flight.gyro_timestamp_us = now + 1; break;
        case 3: s.flight.gyro_timestamp_us = now - 150001; break;
        case 4: s.flight.attitude_timestamp_us = 0; break;
        case 5: s.flight.attitude_timestamp_us = now + 1; break;
        case 6: s.flight.attitude_timestamp_us = now - 200001; break;
        case 7: s.flight.gyro_rad_s[0] = NAN; break;
        case 8: s.flight.gyro_rad_s[1] = INFINITY; break;
        case 9: s.flight.gyro_rad_s[2] = -INFINITY; break;
        case 10: s.flight.gyro_rad_s[0] = 30.01f; break;
        case 11: s.flight.gyro_rad_s[1] = -30.01f; break;
        case 12: s.flight.attitude_valid = 0; break;
        }
        assert(position_hold_controller_step(&controller, &s, now, &intent) != 0);
        assert(!intent.valid && !intent.thrust_valid);
        assert(intent.roll_target_rad == 0 && intent.pitch_target_rad == 0);
    }
    /* A real zero rad/s must not become a nonzero legacy dps value. */
    position_hold_controller_reset(&controller);
    SensorSnapshot s = snapshot(now);
    for (int axis = 0; axis < 3; ++axis) s.flight.gyro_dps[axis] = NAN;
    assert(position_hold_controller_step(&controller, &s, now, &intent) == 0);
    assert(intent.valid && intent.yaw_rate_rad_s == 0);
    /* Existing age limits are inclusive, now evaluated without ms truncation. */
    position_hold_controller_reset(&controller);
    s = snapshot(now);
    s.flight.gyro_timestamp_us = now - 150000;
    s.flight.attitude_timestamp_us = now - 200000;
    assert(position_hold_controller_step(&controller, &s, now, &intent) == 0);
}

static SensorSnapshot history_snapshot(uint64_t now)
{
    SensorSnapshot s = snapshot(now);
    s.flight.gyro_history_count = 8;
    for (unsigned i = 0; i < 8; ++i)
        s.flight.gyro_history[i].timestamp_us = now - 70000 + i * 10000;
    return s;
}

static void test_history_admission(void)
{
    const uint64_t now = 3000000;
    PositionHoldController controller;
    ControlIntent intent;
    for (unsigned fault = 0; fault < 10; ++fault) {
        position_hold_controller_reset(&controller);
        SensorSnapshot s = history_snapshot(now);
        assert(position_hold_controller_step(&controller, &s, now, &intent) == 0);
        assert(intent.valid && intent.thrust_valid);
        assert(controller.core.horizontal_mode == HOLD_HORIZONTAL_POSITION);
        switch (fault) {
        case 0: s.flight.gyro_history_count = FLIGHT_GYRO_HISTORY_MAX + 1; break;
        case 1: s.flight.gyro_history_count = (size_t)-1; break;
        case 2: s.flight.gyro_history[0].timestamp_us = 0; break;
        case 3: s.flight.gyro_history[7].timestamp_us = now + 1; break;
        case 4: s.flight.gyro_history[2].timestamp_us = now - 60000; break;
        case 5: s.flight.gyro_history[2].timestamp_us = now - 65000; break;
        case 6: s.flight.gyro_history[7].timestamp_us = now - 1; break;
        case 7: s.flight.gyro_history[2].gyro_rad_s[2] = NAN; break;
        case 8: s.flight.gyro_history[2].gyro_rad_s[1] = INFINITY; break;
        case 9: s.flight.gyro_history[2].gyro_rad_s[0] = -30.01f; break;
        }
        assert(position_hold_controller_step(&controller, &s, now, &intent) != 0);
        assert(!intent.valid && !intent.thrust_valid);
    }
}

static void test_terrain_step_preserves_altitude(void)
{
    /* Fixed synthetic aircraft height. Surface rises 0.3m then returns.
     * This covers coherent steps only, not arbitrary slopes/IMU fusion. */
    PositionHoldController c;
    ControlIntent intent;
    position_hold_controller_reset(&c);
    SensorSnapshot s = snapshot(1000000);
    assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
    const float thrust = intent.thrust_n;
    for (unsigned i = 1; i <= 70; ++i) {
        s = snapshot(1000000 + (uint64_t)i * 20000);
        s.flow.distance_mm = i <= 35 ? 700 : 1000;
        assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
        assert(fabsf(c.core.height_m - 1.0f) < 1e-6f);
        assert(c.core.height_target_m == 1.0f);
        assert(fabsf(intent.thrust_n - thrust) < 1e-6f);
        assert(!c.core.landing_active);
        if (i == 35) {
            assert(c.core.vertical.terrain_changes == 1);
            assert(fabsf(c.core.vertical.ground_m - 0.3f) < 1e-6f);
        }
    }
    assert(c.core.vertical.terrain_changes == 2);
    assert(fabsf(c.core.vertical.ground_m) < 1e-6f);
}

static void test_takeoff_reference_contract(void)
{
    PositionHoldController c;
    PositionHoldHeightState height = {.height_above_takeoff_m = -123.0f};
    const PositionHoldHeightState untouched = height;
    position_hold_controller_reset(&c);
    assert(position_hold_controller_set_takeoff_reference(NULL, 0.03f) == -1);
    assert(position_hold_controller_set_takeoff_height_target(NULL, 1) == -1);
    assert(position_hold_controller_set_takeoff_height_target(&c, 1) == -1);
    assert(position_hold_controller_height_state(NULL, &height) == -1);
    assert(position_hold_controller_height_state(&c, &height) == -1);
    assert(memcmp(&height, &untouched, sizeof(height)) == 0);
    const float bad_reference[] = {NAN, INFINITY, -0.01f, 5.81f};
    for (unsigned i = 0; i < sizeof(bad_reference) / sizeof(*bad_reference); ++i) {
        const PositionHoldController before = c;
        assert(position_hold_controller_set_takeoff_reference(&c, bad_reference[i]) == -1);
        assert(memcmp(&c, &before, sizeof(c)) == 0);
    }
    assert(position_hold_controller_set_takeoff_reference(&c, 0.03f) == 0);
    const PositionHoldController configured = c;
    assert(position_hold_controller_set_takeoff_reference(&c, 0.04f) == -1);
    assert(position_hold_controller_set_takeoff_height_target(&c, 1) == -1);
    assert(position_hold_controller_height_state(&c, &height) == -1);
    assert(memcmp(&height, &untouched, sizeof(height)) == 0);
    assert(memcmp(&c, &configured, sizeof(c)) == 0);

    ControlIntent intent;
    SensorSnapshot s = snapshot(1000000);
    s.flow.distance_mm = 530;
    assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
    assert(position_hold_controller_height_state(&c, NULL) == -1);
    assert(position_hold_controller_height_state(&c, &height) == 0);
    assert(fabsf(height.height_above_takeoff_m - 0.5f) < 1e-6f);
    assert(fabsf(height.target_above_takeoff_m - 0.5f) < 1e-6f);
    assert(height.ground_above_takeoff_m == 0);
    const float bad_target[] = {NAN, INFINITY, -1, 0, 5.8f};
    for (unsigned i = 0; i < sizeof(bad_target) / sizeof(*bad_target); ++i) {
        const PositionHoldController before = c;
        assert(position_hold_controller_set_takeoff_height_target(&c, bad_target[i]) == -1);
        assert(memcmp(&c, &before, sizeof(c)) == 0);
    }
    assert(position_hold_controller_set_takeoff_reference(&c, 0.03f) == -1);
    assert(position_hold_controller_set_takeoff_height_target(&c, 0.6f) == 0);
    assert(fabsf(c.core.height_target_m - 0.63f) < 1e-6f);
    c.core.range_fault = 1;
    assert(position_hold_controller_set_takeoff_height_target(&c, 0.7f) == -1);
    c.core.range_fault = 0;
    position_hold_controller_request_landing(&c, 1020000, "test_landing");
    const PositionHoldController landing = c;
    assert(position_hold_controller_set_takeoff_height_target(&c, 0.7f) == -1);
    assert(memcmp(&c, &landing, sizeof(c)) == 0);
    position_hold_controller_reset(&c);
    assert(!c.takeoff_reference_set);
    assert(position_hold_controller_height_state(&c, &height) == -1);
    assert(position_hold_controller_set_takeoff_reference(&c, 0.0f) == 0);
}

static void test_takeoff_height_over_steps_and_climb(void)
{
    PositionHoldController c, legacy;
    ControlIntent intent, legacy_intent;
    PositionHoldHeightState height;
    position_hold_controller_reset(&c);
    position_hold_controller_reset(&legacy);
    assert(position_hold_controller_set_takeoff_reference(&c, 0.03f) == 0);
    /* Controller enters above the original surface, not atop an unseen step.
     * Supplying the origin changes coordinates only, not the feedback law. */
    for (unsigned i = 0; i <= 70; ++i) {
        SensorSnapshot s = snapshot(1000000 + (uint64_t)i * 20000);
        s.flow.distance_mm = i > 0 && i <= 35 ? 730 : 1030;
        assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
        assert(position_hold_controller_step(&legacy, &s, s.timestamp_us, &legacy_intent) == 0);
        assert(intent.thrust_n == legacy_intent.thrust_n);
        assert(intent.roll_target_rad == legacy_intent.roll_target_rad);
        assert(intent.pitch_target_rad == legacy_intent.pitch_target_rad);
        assert(position_hold_controller_height_state(&c, &height) == 0);
        assert(fabsf(height.height_above_takeoff_m - 1.0f) < 1e-6f);
        assert(fabsf(height.target_above_takeoff_m - 1.0f) < 1e-6f);
        assert(height.vertical_speed_m_s == 0);
        if (i == 35) {
            assert(fabsf(height.ground_above_takeoff_m - 0.3f) < 1e-6f);
            assert(c.core.vertical.terrain_changes == 1);
        }
    }
    assert(c.core.vertical.terrain_changes == 2);
    assert(fabsf(height.ground_above_takeoff_m) < 1e-6f);
    /* Task changes only Z goal. Nonzero XY anchor/trim reveal resets. */
    c.core.position_north_m = 0.04f;
    c.core.position_east_m = -0.03f;
    c.core.horizontal.integral_north_m_s2 = 0.01f;
    c.core.horizontal.integral_east_m_s2 = -0.02f;
    legacy = c;
    const float hover = intent.thrust_n;
    assert(position_hold_controller_set_takeoff_height_target(&c, 1.1f) == 0);
    SensorSnapshot s = snapshot(2420000);
    s.flow.distance_mm = 1030;
    assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
    assert(position_hold_controller_step(&legacy, &s, s.timestamp_us, &legacy_intent) == 0);
    assert(intent.thrust_n > hover);
    assert(memcmp(&c.core.horizontal, &legacy.core.horizontal, sizeof(c.core.horizontal)) == 0);
    assert(c.core.position_north_m == legacy.core.position_north_m);
    assert(c.core.position_east_m == legacy.core.position_east_m);
    assert(intent.roll_target_rad == legacy_intent.roll_target_rad);
    assert(intent.pitch_target_rad == legacy_intent.pitch_target_rad);
    /* Measured gradual ascent is not frozen or rebased as a terrain step. */
    for (unsigned i = 1; i <= 90; ++i) {
        s = snapshot(2420000 + (uint64_t)i * 20000);
        s.flow.distance_mm = 1030 + (int)(i <= 50 ? i * 2 : 100);
        assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
        assert(position_hold_controller_height_state(&c, &height) == 0);
        assert(fabsf(height.target_above_takeoff_m - 1.1f) < 1e-6f);
        assert(c.core.vertical.terrain_changes == 2);
        assert(!c.core.landing_active);
        if (i == 25) assert(height.vertical_speed_m_s > 0.05f);
    }
    assert(fabsf(height.height_above_takeoff_m - 1.1f) < 0.002f);
    assert(fabsf(height.ground_above_takeoff_m) < 1e-6f);
    assert(height.estimate_mode == VERTICAL_TRACKING);
}

static void test_horizontal_target_interfaces(void)
{
    PositionHoldController c;
    ControlIntent intent, twin_intent;
    const HorizontalTarget position = {
        .mode = HORIZONTAL_TARGET_POSITION, .north = 0.1f, .east = -0.05f,
    };
    const HorizontalTarget velocity = {
        .mode = HORIZONTAL_TARGET_VELOCITY, .north = 0.2f, .east = -0.1f,
    };
    position_hold_controller_reset(&c);
    assert(position_hold_controller_set_horizontal_target(NULL, position) == -1);
    assert(position_hold_controller_set_horizontal_target(&c, position) == -1);
    SensorSnapshot s = snapshot(1000000);
    assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
    PositionHoldController twin = c, expected = c;
    expected.core.horizontal.target = position;
    assert(position_hold_controller_set_horizontal_target(&c, position) == 0);
    assert(memcmp(&c, &expected, sizeof(c)) == 0); /* no anchor/integral/Z reset */
    s = snapshot(1020000);
    assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
    assert(position_hold_controller_step(&twin, &s, s.timestamp_us, &twin_intent) == 0);
    assert(intent.pitch_target_rad > 0 && intent.roll_target_rad < 0);
    assert(intent.thrust_n == twin_intent.thrust_n);
    assert(memcmp(&c.core.altitude, &twin.core.altitude, sizeof(c.core.altitude)) == 0);
    assert(c.core.height_target_m == twin.core.height_target_m);
    assert(c.core.yaw_hold_deg == twin.core.yaw_hold_deg);
    assert(c.core.horizontal.integral_north_m_s2 > 0);

    assert(position_hold_controller_set_horizontal_target(&c, velocity) == 0);
    for (unsigned i = 1; i <= 10; ++i) {
        s = snapshot(1020000 + (uint64_t)i * 20000);
        s.flow.flow_rate_y_rad_s = 0.2f; /* synthetic northward movement */
        assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
        assert(position_hold_controller_step(&twin, &s, s.timestamp_us, &twin_intent) == 0);
        assert(c.core.horizontal_mode == HOLD_HORIZONTAL_VELOCITY);
        assert(!c.core.horizontal_latched);
        assert(intent.thrust_n == twin_intent.thrust_n);
        assert(memcmp(&c.core.altitude, &twin.core.altitude, sizeof(c.core.altitude)) == 0);
    }
    assert(c.core.position_north_m > 0); /* still tracks displacement in velocity mode */
    const float position_before = c.core.position_north_m;
    HorizontalTarget zero_velocity = {.mode = HORIZONTAL_TARGET_VELOCITY};
    assert(position_hold_controller_set_horizontal_target(&c, zero_velocity) == 0);
    assert(c.core.position_north_m == position_before);
    s = snapshot(1240000);
    s.flow.flow_rate_y_rad_s = 0.2f;
    assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
    assert(intent.pitch_target_rad < 0); /* brake, not return-to-origin mode */
    assert(c.core.horizontal_mode == HOLD_HORIZONTAL_VELOCITY);
    HorizontalTarget origin = {.mode = HORIZONTAL_TARGET_POSITION};
    assert(position_hold_controller_set_horizontal_target(&c, origin) == 0);
    s = snapshot(1260000);
    assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
    assert(c.core.horizontal_mode == HOLD_HORIZONTAL_POSITION);
    assert(c.core.position_north_m >= position_before);

    const HorizontalTarget invalid[] = {
        {.mode = (HorizontalTargetMode)-1},
        {.mode = HORIZONTAL_TARGET_POSITION, .north = NAN},
        {.mode = HORIZONTAL_TARGET_POSITION, .east = INFINITY},
        {.mode = HORIZONTAL_TARGET_POSITION, .north = 3.01f},
        {.mode = HORIZONTAL_TARGET_POSITION, .east = -3.01f},
        {.mode = HORIZONTAL_TARGET_VELOCITY, .north = 5, .east = 5},
    };
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(*invalid); ++i) {
        const PositionHoldController before = c;
        assert(position_hold_controller_set_horizontal_target(&c, invalid[i]) == -1);
        assert(memcmp(&c, &before, sizeof(c)) == 0);
    }
    for (unsigned fault = 0; fault < 6; ++fault) {
        PositionHoldController bad = c;
        switch (fault) {
        case 0: bad.core.horizontal_latched = 1; break;
        case 1: bad.core.awaiting_flow_entry = 1; break;
        case 2: bad.core.flow_bad_since_ms = 1200; break;
        case 3: bad.core.horizontal_config_fault = 1; break;
        case 4: bad.core.range_fault = 1; break;
        case 5: bad.core.horizontal_mode = HOLD_HORIZONTAL_LEVEL; break;
        }
        const PositionHoldController before = bad;
        assert(position_hold_controller_set_horizontal_target(&bad, position) == -1);
        assert(memcmp(&bad, &before, sizeof(bad)) == 0);
    }
    position_hold_controller_request_landing(&c, 1280000, "test_landing");
    const PositionHoldController landing = c;
    assert(position_hold_controller_set_horizontal_target(&c, velocity) == -1);
    assert(memcmp(&c, &landing, sizeof(c)) == 0);
}

static void test_movement_target_yields_to_fallback(void)
{
    /* 0=long flow outage, 1=landing, 2=short flow grace then resume. */
    for (unsigned scenario = 0; scenario < 3; ++scenario) {
        PositionHoldController c;
        ControlIntent intent, fallback_intent;
        position_hold_controller_reset(&c);
        SensorSnapshot s = snapshot(1000000);
        assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
        HorizontalTarget moving = {
            .mode = HORIZONTAL_TARGET_VELOCITY, .north = 0.2f, .east = 0.1f,
        };
        assert(position_hold_controller_set_horizontal_target(&c, moving) == 0);
        s = snapshot(1020000);
        assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
        PositionHoldController fallback = c;
        fallback.core.horizontal.target = (HorizontalTarget){0};
        if (scenario == 1) {
            position_hold_controller_request_landing(&c, 1020000, "test_landing");
            position_hold_controller_request_landing(&fallback, 1020000, "test_landing");
        }
        for (unsigned i = 1; i <= 40; ++i) {
            s = snapshot(1020000 + (uint64_t)i * 20000);
            const unsigned outage_frames = scenario == 2 ? 3 : 20;
            if (scenario != 1 && i <= outage_frames) s.flow.flow_quality = 89;
            assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
            assert(position_hold_controller_step(&fallback, &s, s.timestamp_us, &fallback_intent) == 0);
            if (scenario != 2 || i <= outage_frames) {
                assert(intent.roll_target_rad == fallback_intent.roll_target_rad);
                assert(intent.pitch_target_rad == fallback_intent.pitch_target_rad);
            } else {
                assert(intent.pitch_target_rad > fallback_intent.pitch_target_rad);
                assert(!c.core.horizontal_latched);
            }
            assert(intent.thrust_n == fallback_intent.thrust_n);
        }
        /* Latch survives flow reacquisition: never resume stale travel. */
        if (scenario != 2) {
            assert(c.core.horizontal_latched);
            assert(position_hold_controller_set_horizontal_target(&c, moving) == -1);
        }
    }
}

static void test_invalid_range_not_promoted_by_fresh_quality(void)
{
    PositionHoldController c;
    ControlIntent intent;
    position_hold_controller_reset(&c);
    SensorSnapshot s = snapshot(1000000);
    s.flow.range_valid = 0; /* Plausible distance/quality/stamp alone is insufficient. */
    assert(!position_hold_controller_entry_ready(&s, s.timestamp_us));
    assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) != 0);
    assert(!c.core.active && !intent.valid);

    s.flow.range_valid = 1;
    assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
    const uint64_t accepted = c.core.vertical.last_accepted_ms;
    const float before = c.core.vertical.altitude_m;
    for (unsigned i = 1; i <= 8; ++i) {
        s = snapshot(1000000 + i * 20000ULL);
        s.flow.distance_mm = 900; /* Within numerical range, but explicitly invalid. */
        s.flow.range_valid = 0;
        assert(position_hold_controller_step(&c, &s, s.timestamp_us, &intent) == 0);
        assert(c.core.vertical.last_accepted_ms == accepted);
        assert(fabsf(c.core.vertical.altitude_m - before) < 1e-6f);
        assert(c.core.horizontal_mode != HOLD_HORIZONTAL_POSITION);
        assert(!c.core.landed);
    }
}

/* In-place yaw spin at +90 deg/s (compass CW), flow sensor mounted 43mm
 * BEHIND the rotation center: rigid-body kinematics moves the sensor itself
 * left at w*r = 1.5708 * 0.043 = 0.0675 m/s. The synthetic flow reports
 * exactly that sensor motion. Without the offset the phantom survives in
 * the estimate; with the declared offset the CENTER velocity returns to ~0.
 * Signs are a software contract through the real estimation path; the
 * physical sign is verified only by flight data. */
static void test_lever_arm_offset_compensation(void)
{
    const float h = 0.5f;
    Mtf02Sample flow = {0};
    flow.received_ms = flow.range_received_ms = 1000;
    flow.flow_delta_ms = 20;
    flow.distance_mm = 500;
    flow.flow_quality = 120;
    flow.range_quality = 255;
    flow.valid = flow.range_valid = 1;
    flow.flow_rate_x_rad_s = 0.0675f / h; /* sensor-left motion over height */
    flow.flow_rate_y_rad_s = 0.0f;
    MspClient fc = {0};
    fc.attitude_valid = fc.imu_valid = 1;
    fc.last_attitude_ms = fc.last_imu_ms = 1000;
    fc.yaw_deg = 0.0f;

    Mtf02Sample flow2 = flow;
    flow2.received_ms = flow2.range_received_ms = 1020;
    MspClient fc2 = fc;
    fc2.yaw_deg = 1.8f; /* +1.8 deg over 20 ms = +90 deg/s compass */
    fc2.last_attitude_ms = fc2.last_imu_ms = 1020;

    /* Legacy co-located estimate: the phantom sensor motion survives. */
    HoldPrefilter pre;
    position_hold_prefilter_reset(&pre);
    position_hold_prefilter_observe(&pre, &flow, 1000, &fc,
                                    MTF02_CONFIGURED_ALIGNMENT, 0.0f,
                                    0.0f, 0.0f);
    assert(pre.flow_initialized);
    position_hold_prefilter_observe(&pre, &flow2, 1020, &fc2,
                                    MTF02_CONFIGURED_ALIGNMENT, 0.0f,
                                    0.0f, 0.0f);
    assert(pre.flow_initialized);
    assert(fabsf(pre.matched_velocity_m_s[0]) < 5e-3f);
    assert(fabsf(pre.matched_velocity_m_s[1] + 0.0675f) < 5e-3f);

    /* Same spin WITH the declared rear-mount offset: center ~zero. */
    position_hold_prefilter_reset(&pre);
    position_hold_prefilter_observe(&pre, &flow, 1000, &fc,
                                    MTF02_CONFIGURED_ALIGNMENT, 0.0f,
                                    -0.043f, 0.0f);
    assert(pre.flow_initialized);
    position_hold_prefilter_observe(&pre, &flow2, 1020, &fc2,
                                    MTF02_CONFIGURED_ALIGNMENT, 0.0f,
                                    -0.043f, 0.0f);
    assert(pre.flow_initialized);
    assert(fabsf(pre.matched_velocity_m_s[0]) < 5e-3f);
    assert(fabsf(pre.matched_velocity_m_s[1]) < 5e-3f);
}

int main(void)
{
    test_invalid_range_not_promoted_by_fresh_quality();
    test_calibrated_flow_axes();
    test_rotation_compensation_contract();
    test_lever_arm_offset_compensation();
    test_control_gyro_admission();
    test_history_admission();
    test_terrain_step_preserves_altitude();
    test_takeoff_reference_contract();
    test_takeoff_height_over_steps_and_climb();
    test_horizontal_target_interfaces();
    test_movement_target_yields_to_fallback();
    PositionHoldController controller;
    ControlIntent intent;
    position_hold_controller_reset(&controller);

    SensorSnapshot s = snapshot(1000000);
    assert(position_hold_controller_step(&controller, &s, s.timestamp_us, &intent) == 0);
    assert(intent.valid && intent.thrust_valid);
    assert(intent.roll_pitch_mode == CONTROL_ROLL_PITCH_ANGLE);
    assert(intent.roll_target_rad == 0.0f && intent.pitch_target_rad == 0.0f);
    assert(intent.roll_rate_rad_s == 0.0f && intent.pitch_rate_rad_s == 0.0f);
    assert(isfinite(intent.yaw_rate_rad_s));
    assert(intent.thrust_n > 0.0f);
    assert(position_hold_controller_state(&controller)->active);

    /* A short flow-quality loss keeps the controller alive and bounded. */
    for (uint64_t t = 1020000; t <= 1120000; t += 20000) {
        s = snapshot(t);
        s.flow.flow_quality = 89;
        assert(position_hold_controller_step(&controller, &s, t, &intent) == 0);
        assert(intent.valid && intent.thrust_n > 0.0f);
    }

    /* The original core's independent height-fault path must eventually latch
     * landing instead of silently returning to manual control. */
    for (uint64_t t = 1140000; t <= 2200000; t += 20000) {
        s = snapshot(t);
        s.flow.distance_mm = 79;
        assert(position_hold_controller_step(&controller, &s, t, &intent) == 0);
        assert(intent.valid && intent.thrust_n >= 0.0f);
    }
    assert(position_hold_controller_state(&controller)->landing_active);

    /* An already tilted aircraft still receives an absolute level target,
     * not the old attitude-error-derived rate masquerading as an angle. */
    position_hold_controller_reset(&controller);
    s = snapshot(3000000);
    s.flight.roll_deg = 10.0f;
    s.flight.pitch_deg = -8.0f;
    assert(position_hold_controller_step(&controller, &s, s.timestamp_us, &intent) == 0);
    assert(intent.roll_pitch_mode == CONTROL_ROLL_PITCH_ANGLE);
    assert(intent.roll_target_rad == 0.0f && intent.pitch_target_rad == 0.0f);
    assert(intent.roll_rate_rad_s == 0.0f && intent.pitch_rate_rad_s == 0.0f);
    s.flight.attitude_valid = 0;
    assert(position_hold_controller_step(&controller, &s, s.timestamp_us, &intent) != 0);
    assert(!intent.valid && !intent.thrust_valid);
    assert(intent.roll_target_rad == 0.0f && intent.pitch_target_rad == 0.0f);

    puts("position_hold adapter/core PASS");
    return 0;
}
