#include "miromsp/msp_control_output.h"
#include "altitude_feedback.h"
#include "drone_flight_constants.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static MspControlOutputConfig config(int include_throttle);

static void test_height_feedback_around_initial_rc(void)
{
    MspControlOutputConfig c = config(1);
    c.hover_anchor_enabled = 1;
    c.hover_reference_n = FLIGHT_MASS_KG * 9.81f;
    c.hover_reference_rc = 1700;
    const AltitudeFeedbackInput level = {.target_height_m = 1,
        .height_m = 1, .vertical_cos = 1,
        .step_dt_s = .02f, .correction_dt_s = .02f};
    const float offsets[] = {0, .1f, -.1f, 0, 0};
    const float speeds[] = {0, 0, 0, -.2f, .2f};
    for (unsigned j = 0; j < 5; ++j) {
        AltitudeFeedback z = {.thrust_n = c.hover_reference_n};
        AltitudeFeedbackInput in = level;
        in.target_height_m += offsets[j];
        in.speed_m_s = speeds[j];
        for (int k = 0; k < 10; ++k) altitude_feedback_step(&z, &in);
        ControlIntent control = {.valid = 1, .thrust_valid = 1, .thrust_n = z.thrust_n};
        MspRcCommand out;
        assert(msp_control_output_encode(&control, &c, &out) == 0);
        if (j == 0) assert(out.channels[2] == 1700);
        if (j == 1 || j == 3) assert(out.channels[2] > 1700 && z.integral_m_s2 > 0);
        if (j == 2 || j == 4) assert(out.channels[2] < 1700 && z.integral_m_s2 < 0);
        /* Prediction does not learn from absent/terrain-candidate evidence. */
        const float before = z.integral_m_s2;
        in.predicting = 1; in.recovery_force_n = z.thrust_n;
        for (int k = 0; k < 10; ++k) altitude_feedback_step(&z, &in);
        assert(z.integral_m_s2 == before);
    }
}

static void test_hover_anchor(void)
{
    MspControlOutputConfig c = config(1);
    c.hover_anchor_enabled = 1;
    c.hover_reference_n = 1.0791f; /* Legacy controller coordinate, not weighing. */
    c.hover_reference_rc = 1700;
    ControlIntent in = {.valid = 1, .thrust_valid = 1,
        .thrust_n = c.hover_reference_n};
    MspRcCommand out;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[2] == 1700);
    in.thrust_n += 0.1f;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[2] == 1720); /* Original slope 200 RC/N. */
    in.thrust_n -= 0.2f;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[2] == 1680);
    uint16_t previous = c.throttle_min_us;
    for (int k = 0; k <= 5000; ++k) {
        in.thrust_n = k * 0.001f;
        assert(msp_control_output_encode(&in, &c, &out) == 0);
        assert(out.channels[2] >= previous && out.channels[2] <= c.throttle_max_us);
        previous = out.channels[2];
    }
    in.thrust_n = 0;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[2] == c.throttle_min_us); /* Never lift stop to hover. */
    in.throttle_us_valid = 1; in.throttle_us = 1000;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[2] == 1000);
    in.throttle_us_valid = 0;
    const MspControlOutputConfig good = c;
    const float bad[] = {NAN, INFINITY, -INFINITY, 0, 4};
    for (unsigned j = 0; j < sizeof(bad)/sizeof(bad[0]); ++j) {
        c = good; c.hover_reference_n = bad[j];
        assert(msp_control_output_encode(&in, &c, &out) != 0);
        c = good; c.thrust_min_n = bad[j];
        if (j < 3) assert(msp_control_output_encode(&in, &c, &out) != 0);
        c = good; c.thrust_max_n = bad[j];
        if (j != 4) assert(msp_control_output_encode(&in, &c, &out) != 0);
    }
    c = good; c.hover_reference_rc = c.throttle_min_us;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    c = good; c.hover_reference_rc = c.throttle_max_us;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
}

static void test_actual_angle(void)
{
    MspControlOutputConfig c = config(1);
    c.roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE;
    c.angle_mapping = MSP_ANGLE_BF_ACTUAL_EXPO0;
    c.angle_limit_rad[0] = c.angle_limit_rad[1] = 1.0471975512f;
    ControlIntent in = {.valid = 1, .throttle_us_valid = 1,
        .throttle_us = 1000, .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE};
    MspRcCommand out;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    for (int i = 0; i < 2; ++i) {
        c.actual_angle.center_dps[i] = 70;
        c.actual_angle.max_dps[i] = 670;
        c.actual_angle.rate_clip_dps[i] = 1998;
    }
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[0] == 1500 && out.channels[1] == 1500);
    in.roll_target_rad = c.angle_limit_rad[0] / 6; /* +10 degrees */
    in.pitch_target_rad = -in.roll_target_rad;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[0] == 1688 && out.channels[1] == 1312);
    assert(out.channels[2] == 1000 && out.channels[3] == 1500);

    /* Independent forward polynomial across every integer RC value. */
    for (int rc = 1000; rc <= 2000; ++rc) {
        const double x = (rc - 1500) / 500.0;
        const double rate = 70 * x + 600 * x * fabs(x);
        in.roll_target_rad = (float)(c.angle_limit_rad[0] * rate / 670);
        in.pitch_target_rad = -in.roll_target_rad;
        assert(msp_control_output_encode(&in, &c, &out) == 0);
        assert(out.channels[0] == rc && out.channels[1] == 3000 - rc);
    }
    uint16_t previous = 1000;
    for (int i = -2000; i <= 2000; ++i) {
        in.roll_target_rad = c.angle_limit_rad[0] * i / 1000;
        in.pitch_target_rad = -in.roll_target_rad;
        assert(msp_control_output_encode(&in, &c, &out) == 0);
        assert(out.channels[0] >= previous);
        previous = out.channels[0];
        const double x = (out.channels[0] - 1500) / 500.0;
        const double forward = (70*x + 600*x*fabs(x)) / 670;
        const double wanted = fmax(-1, fmin(1, i / 1000.0));
        assert(fabs(forward - wanted) < 0.002); /* integer RC quantization */
    }
    in.roll_target_rad = 1e-30f;
    in.pitch_target_rad = -1e-30f;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[0] == 1500 && out.channels[1] == 1500);
    /* Separate axis parameters and the degenerate linear C=M branch. */
    c.actual_angle.max_dps[1] = 70;
    in.roll_target_rad = c.angle_limit_rad[0] / 2;
    in.pitch_target_rad = c.angle_limit_rad[1] / 2;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[0] > 1750 && out.channels[1] == 1750);
    const MspControlOutputConfig good = c;
    const float bad[] = {0, -1, NAN, INFINITY};
    for (int axis = 0; axis < 2; ++axis) {
        for (unsigned j = 0; j < sizeof(bad)/sizeof(bad[0]); ++j) {
            c = good; c.actual_angle.center_dps[axis] = bad[j];
            assert(msp_control_output_encode(&in, &c, &out) != 0);
            c = good; c.actual_angle.max_dps[axis] = bad[j];
            assert(msp_control_output_encode(&in, &c, &out) != 0);
            c = good; c.actual_angle.rate_clip_dps[axis] = bad[j];
            assert(msp_control_output_encode(&in, &c, &out) != 0);
        }
        c = good; c.actual_angle.max_dps[axis] = 69;
        assert(msp_control_output_encode(&in, &c, &out) != 0);
        c = good; c.actual_angle.rate_clip_dps[axis] = 69;
        assert(msp_control_output_encode(&in, &c, &out) != 0);
        c = good; c.actual_angle.expo[axis] = 1;
        assert(msp_control_output_encode(&in, &c, &out) != 0);
    }
    c = good; c.actual_angle.deadband = 1;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    c = good; c.angle_mapping = (MspAngleMapping)99;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    c = good; c.rc_min_us = 999;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    c = good; c.rc_mid_us = 1501;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    c = good; c.rc_max_us = 2001;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
}

static void test_angle_contract(void)
{
    MspControlOutputConfig c = config(1);
    ControlIntent in = {.valid = 1, .throttle_us_valid = 1,
        .throttle_us = 1000, .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE,
        .roll_target_rad = 0.25f, .pitch_target_rad = -0.25f};
    MspRcCommand out;
    assert(msp_control_output_encode(&in, &c, &out) != 0); /* mode mismatch */
    c.roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE;
    assert(msp_control_output_encode(&in, &c, &out) != 0); /* no calibration */
    c.angle_limit_rad[0] = c.angle_limit_rad[1] = 0.5f; /* mock only */
    in.roll_rate_rad_s = NAN; /* inactive legacy fields must not be used */
    in.pitch_rate_rad_s = NAN;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[0] == 1750 && out.channels[1] == 1250);
    assert(out.channels[2] == 1000 && out.channels[3] == 1500);
    in.roll_target_rad = 0.0f; in.pitch_target_rad = 0.0f;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[0] == 1500 && out.channels[1] == 1500);
    in.roll_target_rad = 1.0f; in.pitch_target_rad = -1.0f;
    assert(msp_control_output_encode(&in, &c, &out) == 0);
    assert(out.channels[0] == 2000 && out.channels[1] == 1000);
    in.roll_target_rad = NAN;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    in.roll_target_rad = 0.0f; in.pitch_target_rad = INFINITY;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    in.pitch_target_rad = 0.0f;
    c.angle_limit_rad[0] = INFINITY;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    c.angle_limit_rad[0] = -0.5f;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
    c.angle_limit_rad[0] = 0.5f;
    in.roll_pitch_mode = CONTROL_ROLL_PITCH_RATE;
    assert(msp_control_output_encode(&in, &c, &out) != 0);
}

static void test_aetr_wire_order(int actual)
{
    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    msp_client_t client = {0};
    client.io.fd = sockets[0];
    MspControlOutputConfig c = config(1);
    c.include_arm_aux1 = 1;
    ControlIntent intent = {0};
    intent.valid = intent.arm_valid = intent.throttle_us_valid = 1;
    intent.roll_rate_rad_s = 1.0f;
    intent.pitch_rate_rad_s = -1.0f;
    intent.yaw_rate_rad_s = 2.0f;
    intent.throttle_us = 1000;
    if (actual) {
        c.roll_pitch_mode = intent.roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE;
        c.angle_mapping = MSP_ANGLE_BF_ACTUAL_EXPO0;
        for (int i = 0; i < 2; ++i) {
            c.angle_limit_rad[i] = 1.0471975512f;
            c.actual_angle.center_dps[i] = 70;
            c.actual_angle.max_dps[i] = 670;
            c.actual_angle.rate_clip_dps[i] = 1998;
        }
        intent.roll_target_rad = c.angle_limit_rad[0] / 6;
        intent.pitch_target_rad = -intent.roll_target_rad;
    }
    assert(msp_control_output_send(&client, &intent, &c) == 0);
    uint8_t wire[16];
    size_t used = 0;
    while (used < sizeof(wire)) {
        ssize_t n = read(sockets[1], wire + used, sizeof(wire) - used);
        assert(n > 0);
        used += (size_t)n;
    }
    msp_parser_t parser;
    msp_parser_init(&parser);
    msp_frame_t frame;
    int complete = 0;
    for (size_t i = 0; i < sizeof(wire); ++i)
        complete += msp_parser_feed(&parser, wire[i], &frame);
    assert(complete == 1 && frame.cmd == MSP_SET_RAW_RC && frame.len == 10);
    const uint16_t expected[] = {actual ? 1688 : 1750,
        actual ? 1312 : 1250, 1000, 1750, 2000};
    for (unsigned i = 0; i < 5; ++i)
        assert((uint16_t)(frame.data[2*i] | frame.data[2*i+1] << 8) == expected[i]);
    close(sockets[0]); close(sockets[1]);
}

static MspControlOutputConfig config(int include_throttle)
{
    MspControlOutputConfig c;
    memset(&c, 0, sizeof(c));
    c.rc_min_us = 1000;
    c.rc_mid_us = 1500;
    c.rc_max_us = 2000;
    c.rate_limit_rad_s[0] = 2.0f;
    c.rate_limit_rad_s[1] = 2.0f;
    c.rate_limit_rad_s[2] = 4.0f;
    c.include_throttle = (uint8_t)include_throttle;
    c.thrust_min_n = 0.0f;
    c.thrust_max_n = 4.0f;
    c.throttle_min_us = 1100;
    c.throttle_max_us = 1900;
    c.aux1_disarmed_us = 2000;
    c.aux1_armed_us = 1000;
    return c;
}

int main(void)
{
    test_hover_anchor();
    test_height_feedback_around_initial_rc();
    test_actual_angle();
    test_angle_contract();
    test_aetr_wire_order(0);
    test_aetr_wire_order(1);
    ControlIntent intent;
    MspRcCommand command;
    MspControlOutputConfig c = config(0);
    memset(&intent, 0, sizeof(intent));
    intent.valid = 1;

    assert(msp_control_output_encode(&intent, &c, &command) != 0);
    c = config(1);
    intent.throttle_us_valid = 1;
    intent.throttle_us = 1000;
    assert(msp_control_output_encode(&intent, &c, &command) == 0);
    assert(command.channel_count == 4 && command.override_mask == 0x0F);
    assert(command.channels[0] == 1500 && command.channels[1] == 1500);

    intent.roll_rate_rad_s = 3.0f;
    intent.pitch_rate_rad_s = -3.0f;
    intent.yaw_rate_rad_s = 8.0f;
    assert(msp_control_output_encode(&intent, &c, &command) == 0);
    assert(command.channels[0] == 2000);
    assert(command.channels[1] == 1000);
    assert(command.channels[3] == 2000);
    assert(command.channels[2] == 1000);
    /* Apply the actual FC RX map [0,1,3,2]: internal R/P/Y/T must
     * recover distinct yaw and throttle rather than swapping them. */
    const unsigned rx_map[] = {0, 1, 3, 2};
    assert(command.channels[rx_map[2]] == 2000);
    assert(command.channels[rx_map[3]] == 1000);

    c = config(1);
    intent.throttle_us_valid = 0;
    intent.thrust_valid = 1;
    intent.thrust_n = 2.0f;
    assert(msp_control_output_encode(&intent, &c, &command) == 0);
    assert(command.channel_count == 4 && command.override_mask == 0x0F);
    assert(command.channels[2] == 1500);

    c.include_arm_aux1 = 1;
    intent.arm_valid = 1;
    intent.arm = 0;
    assert(msp_control_output_encode(&intent, &c, &command) == 0);
    assert(command.channel_count == 5 && command.override_mask == 0x1F);
    assert(command.channels[4] == 2000);
    intent.arm = 1;
    assert(msp_control_output_encode(&intent, &c, &command) == 0);
    assert(command.channels[4] == 1000);

    intent.throttle_us_valid = 1;
    intent.throttle_us = 1000;
    assert(msp_control_output_encode(&intent, &c, &command) == 0);
    assert(command.channels[2] == 1000);

    intent.throttle_us_valid = 0;
    MspControlOutputConfig invalid = config(0);
    invalid.include_arm_aux1 = 1;
    assert(msp_control_output_encode(&intent, &invalid, &command) != 0);

    intent.thrust_valid = 0;
    assert(msp_control_output_encode(&intent, &c, &command) != 0);
    intent.thrust_valid = 1;
    MspControlOutputConfig legacy = c;
    legacy.aux1_disarmed_us = 1000;
    legacy.aux1_armed_us = 2000;
    assert(msp_control_output_encode(&intent, &legacy, &command) != 0);
    intent.roll_rate_rad_s = NAN;
    assert(msp_control_output_encode(&intent, &c, &command) != 0);

    puts("MSP control output mapping and takeover mask PASS");
    return 0;
}
