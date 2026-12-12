#include "altitude_feedback.h"
#include "horizontal_feedback.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_vertical_feedback(void)
{
    AltitudeFeedback z = {.thrust_n = 0.110f * 9.81f};
    AltitudeFeedbackInput in = {
        .target_height_m = 1.0f, .height_m = 1.0f,
        .vertical_cos = 1.0f, .correction_dt_s = 0.02f, .step_dt_s = 0.02f,
    };
    altitude_feedback_step(&z, &in);
    const float hover = z.thrust_n;
    assert(fabsf(hover - 1.0791f) < 1e-6f && z.target_speed_m_s == 0);
    in.target_height_m = 1.1f;
    altitude_feedback_step(&z, &in);
    assert(z.target_speed_m_s > 0 && z.thrust_n > hover);
    assert(fabsf(z.integral_m_s2 - 0.012f) < 1e-6f);
    assert(fabsf(z.thrust_n - hover - 0.07f) < 1e-6f); /* inherited slew */
    in.target_height_m = 0.9f;
    for (unsigned i = 0; i < 10; ++i) altitude_feedback_step(&z, &in);
    assert(z.thrust_n < hover && z.target_speed_m_s < 0);
    in.landing = 1;
    in.target_height_m = 2.0f;
    altitude_feedback_step(&z, &in);
    assert(z.target_speed_m_s == 0); /* no ascent during landing */
    in.predicting = 1;
    in.landing_hover_force_n = hover;
    in.landing_elapsed_s = 1;
    for (unsigned i = 0; i < 10; ++i) altitude_feedback_step(&z, &in);
    assert(fabsf(z.thrust_n - hover * 0.94f) < 1e-6f);
    in.landed = 1;
    for (unsigned i = 0; i < 50; ++i) altitude_feedback_step(&z, &in);
    assert(z.thrust_n == 0);
}

static void test_horizontal_feedback(void)
{
    HorizontalFeedback xy = {
        .integral_north_m_s2 = 0.01f, .integral_east_m_s2 = -0.02f,
    };
    HorizontalFeedbackInput in = {
        .position_north_m = 0.04f, .position_east_m = -0.03f,
        .feedback_available = 1, .hold_position = 1,
        .step_dt_s = 0.02f, .landing_scale = 1,
    };
    horizontal_feedback_step(&xy, &in);
    assert(fabsf(xy.accel_north_m_s2 + 0.042f) < 1e-6f);
    assert(fabsf(xy.accel_east_m_s2 - 0.019f) < 1e-6f);
    float tilt[2];
    horizontal_feedback_tilt(&xy, 0, tilt);
    assert(fabsf(tilt[0] - atan2f(0.019f, 9.81f)) < 1e-7f);
    assert(fabsf(tilt[1] - atan2f(-0.042f, 9.81f)) < 1e-7f);
    in.position_north_m = 100;
    in.position_east_m = 100;
    horizontal_feedback_step(&xy, &in);
    assert(fabsf(hypotf(xy.accel_north_m_s2, xy.accel_east_m_s2) - 1.5f) < 1e-6f);
    in.braking = 1;
    in.hold_position = 0;
    in.velocity_north_m_s = -1;
    const HorizontalFeedback before = xy;
    horizontal_feedback_step(&xy, &in);
    assert(hypotf(xy.accel_north_m_s2 - before.accel_north_m_s2,
                  xy.accel_east_m_s2 - before.accel_east_m_s2) <= 0.060001f);
    in.level_required = 1;
    horizontal_feedback_step(&xy, &in);
    assert(xy.accel_north_m_s2 == 0 && xy.accel_east_m_s2 == 0);
}

static void test_independent_channels(void)
{
    AltitudeFeedback z = {.thrust_n = 1.0791f};
    const AltitudeFeedbackInput zin = {
        .target_height_m = 1.1f, .height_m = 1.0f, .vertical_cos = 1,
        .step_dt_s = 0.02f, .correction_dt_s = 0.02f,
    };
    HorizontalFeedback xy = {0};
    HorizontalFeedbackInput xyin = {
        .position_north_m = 0.1f, .hold_position = 1,
        .feedback_available = 1, .step_dt_s = 0.02f, .landing_scale = 1,
    };
    const HorizontalFeedback untouched = xy;
    altitude_feedback_step(&z, &zin); /* No horizontal argument available. */
    assert(memcmp(&xy, &untouched, sizeof(xy)) == 0);
    const AltitudeFeedback z_before_xy = z;
    horizontal_feedback_step(&xy, &xyin); /* No vertical argument available. */
    assert(memcmp(&z, &z_before_xy, sizeof(z)) == 0);
    assert(xy.accel_north_m_s2 < 0 && z.thrust_n > 1.0791f);
    /* Same height loop runs while horizontal motion needs different tilt. */
    AltitudeFeedback z_twin = z;
    xyin.velocity_east_m_s = 0.4f;
    horizontal_feedback_step(&xy, &xyin);
    altitude_feedback_step(&z, &zin);
    altitude_feedback_step(&z_twin, &zin);
    assert(memcmp(&z, &z_twin, sizeof(z)) == 0);
    assert(xy.accel_east_m_s2 < 0);
}

static void test_horizontal_trim_ownership(void)
{
    HorizontalFeedback xy = {0};
    HorizontalFeedbackInput in = {
        .position_north_m = 0.04f, .position_east_m = -0.03f,
        .step_dt_s = 0.02f,
    };
    AltitudeFeedback z = {.integral_m_s2 = 0.5f, .thrust_n = 1.1f};
    const AltitudeFeedback before = z;
    horizontal_feedback_integrate(&xy, &in);
    assert(fabsf(xy.integral_north_m_s2 + 0.0002f) < 1e-8f);
    assert(fabsf(xy.integral_east_m_s2 - 0.00015f) < 1e-8f);
    assert(memcmp(&z, &before, sizeof(z)) == 0);
    in.braking = 1;
    in.velocity_north_m_s = 0.2f;
    in.velocity_east_m_s = -0.1f;
    horizontal_feedback_integrate(&xy, &in);
    assert(fabsf(xy.integral_north_m_s2 + 0.0026f) < 1e-8f);
    assert(fabsf(xy.integral_east_m_s2 - 0.00135f) < 1e-8f);
    const HorizontalFeedback saved = xy;
    in.velocity_north_m_s = 10;
    horizontal_feedback_integrate(&xy, &in); /* saturated: freeze trim */
    assert(memcmp(&xy, &saved, sizeof(xy)) == 0);
    in.velocity_north_m_s = in.velocity_east_m_s = 0;
    in.braking = 0;
    in.position_north_m = 0.1f;
    in.position_east_m = -0.1f;
    for (unsigned i = 0; i < 10000; ++i)
        horizontal_feedback_integrate(&xy, &in);
    assert(xy.integral_north_m_s2 >= -0.6f && xy.integral_east_m_s2 <= 0.6f);
}

static void test_explicit_horizontal_targets(void)
{
    HorizontalFeedback xy = {
        .target = {.mode = HORIZONTAL_TARGET_POSITION, .north = 0.2f, .east = -0.1f},
    };
    HorizontalFeedbackInput in = {
        .position_north_m = 0.1f, .position_east_m = -0.05f,
        .track_target = 1, .feedback_available = 1, .hold_position = 1,
        .step_dt_s = 0.02f, .landing_scale = 1,
    };
    horizontal_feedback_step(&xy, &in);
    assert(fabsf(xy.accel_north_m_s2 - 0.13f) < 1e-6f);
    assert(fabsf(xy.accel_east_m_s2 + 0.065f) < 1e-6f);
    horizontal_feedback_integrate(&xy, &in);
    assert(fabsf(xy.integral_north_m_s2 - 0.0005f) < 1e-8f);
    assert(fabsf(xy.integral_east_m_s2 + 0.00025f) < 1e-8f);

    xy = (HorizontalFeedback){
        .target = {.mode = HORIZONTAL_TARGET_VELOCITY, .north = 0.2f, .east = -0.1f},
    };
    in.hold_position = 0;
    in.velocity_north_m_s = 0.05f;
    in.velocity_east_m_s = -0.025f;
    horizontal_feedback_step(&xy, &in);
    assert(fabsf(xy.accel_north_m_s2 - 0.36f) < 1e-6f);
    assert(fabsf(xy.accel_east_m_s2 + 0.18f) < 1e-6f);
    horizontal_feedback_integrate(&xy, &in);
    assert(fabsf(xy.integral_north_m_s2 - 0.0018f) < 1e-8f);
    assert(fabsf(xy.integral_east_m_s2 + 0.0009f) < 1e-8f);
    /* Same feedback estimate, suppressed moving target: zero-speed brake. */
    xy.integral_north_m_s2 = xy.integral_east_m_s2 = 0;
    in.track_target = 0;
    horizontal_feedback_step(&xy, &in);
    assert(fabsf(xy.accel_north_m_s2 + 0.12f) < 1e-6f);
    assert(fabsf(xy.accel_east_m_s2 - 0.06f) < 1e-6f);
    /* Zero-speed target also brakes; it never applies the position term. */
    in.track_target = 1;
    xy.target.north = xy.target.east = 0;
    horizontal_feedback_step(&xy, &in);
    assert(fabsf(xy.accel_north_m_s2 + 0.12f) < 1e-6f);
    in.position_north_m = 2;
    horizontal_feedback_step(&xy, &in);
    assert(fabsf(xy.accel_north_m_s2 + 0.12f) < 1e-6f);
    xy.target.north = 0.2f;
    in.velocity_north_m_s = in.velocity_east_m_s = 0;
    horizontal_feedback_step(&xy, &in);
    float tilt[2];
    horizontal_feedback_tilt(&xy, 90.0f, tilt);
    assert(tilt[0] < 0 && fabsf(tilt[1]) < 1e-6f);
}

int main(void)
{
    test_vertical_feedback();
    test_horizontal_feedback();
    test_independent_channels();
    test_horizontal_trim_ownership();
    test_explicit_horizontal_targets();
    puts("independent altitude and horizontal feedback PASS");
    return 0;
}
