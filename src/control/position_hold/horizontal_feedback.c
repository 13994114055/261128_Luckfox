#include "horizontal_feedback.h"

#include <math.h>

#define HORIZONTAL_BRAKE_JERK_M_S3 3.0f
#define HORIZONTAL_MAX_TILT_RAD 0.17453293f
#define DEG_TO_RAD 0.01745329251994329577f
#define HORIZONTAL_INTEGRAL_GAIN 0.25f
#define HORIZONTAL_BRAKE_INTEGRAL_GAIN 0.60f
#define HORIZONTAL_MAX_TRIM_ACCEL_M_S2 0.60f

static float clip(float value, float lower, float upper)
{
    return fminf(upper, fmaxf(lower, value));
}

static void target_errors(const HorizontalFeedback *state,
                           const HorizontalFeedbackInput *input,
                           float position[2], float velocity[2])
{
    position[0] = input->position_north_m;
    position[1] = input->position_east_m;
    velocity[0] = input->velocity_north_m_s;
    velocity[1] = input->velocity_east_m_s;
    if (!input->track_target) return;
    if (state->target.mode == HORIZONTAL_TARGET_POSITION) {
        position[0] -= state->target.north;
        position[1] -= state->target.east;
    } else {
        velocity[0] -= state->target.north;
        velocity[1] -= state->target.east;
    }
}

void horizontal_feedback_step(HorizontalFeedback *state,
                               const HorizontalFeedbackInput *input)
{
    float position[2], velocity[2];
    target_errors(state, input, position, velocity);
    float acceleration_north = 0.0f, acceleration_east = 0.0f;
    if (input->feedback_available && !input->landed) {
        acceleration_north=-HORIZONTAL_VELOCITY_GAIN*velocity[0]+state->integral_north_m_s2;
        acceleration_east=-HORIZONTAL_VELOCITY_GAIN*velocity[1]+state->integral_east_m_s2;
        if (input->hold_position) {
            acceleration_north-=HORIZONTAL_POSITION_GAIN*position[0];
            acceleration_east-=HORIZONTAL_POSITION_GAIN*position[1];
        }
    }
    int braking=input->braking;
    float horizontal_limit=braking?HORIZONTAL_BRAKE_MAX_ACCEL_M_S2:HORIZONTAL_MAX_ACCEL_M_S2;
    float acceleration_magnitude = hypotf(acceleration_north, acceleration_east);
    if (acceleration_magnitude > horizontal_limit) {
        float scale = horizontal_limit / acceleration_magnitude;
        acceleration_north *= scale;
        acceleration_east *= scale;
    }
    acceleration_north *= input->landing_scale;
    acceleration_east *= input->landing_scale;
    int level_recovery=input->level_required;
    if (level_recovery) acceleration_north=acceleration_east=0.0f;
    if (braking && !level_recovery && input->step_dt_s>0.0f) {
        float dn=acceleration_north-state->accel_north_m_s2;
        float de=acceleration_east-state->accel_east_m_s2;
        float delta=hypotf(dn,de),max_delta=HORIZONTAL_BRAKE_JERK_M_S3*input->step_dt_s;
        if (delta>max_delta) {
            acceleration_north=state->accel_north_m_s2+dn*max_delta/delta;
            acceleration_east=state->accel_east_m_s2+de*max_delta/delta;
        }
    }
    if (input->landed) acceleration_north=acceleration_east=0.0f;
    state->accel_north_m_s2=acceleration_north;
    state->accel_east_m_s2=acceleration_east;
}

void horizontal_feedback_integrate(HorizontalFeedback *state,
                                    const HorizontalFeedbackInput *input)
{
    float position[2], velocity[2];
    target_errors(state, input, position, velocity);
    const int brake = input->braking;
    const int velocity_only = brake ||
        (input->track_target && state->target.mode == HORIZONTAL_TARGET_VELOCITY);
    float raw_an = -HORIZONTAL_VELOCITY_GAIN * velocity[0];
    float raw_ae = -HORIZONTAL_VELOCITY_GAIN * velocity[1];
    if (!velocity_only) {
        raw_an -= HORIZONTAL_POSITION_GAIN * position[0];
        raw_ae -= HORIZONTAL_POSITION_GAIN * position[1];
    }
    const float limit = brake ? HORIZONTAL_BRAKE_MAX_ACCEL_M_S2 : HORIZONTAL_MAX_ACCEL_M_S2;
    if (hypotf(raw_an + state->integral_north_m_s2,
               raw_ae + state->integral_east_m_s2) < limit) {
        const float in = velocity_only ? HORIZONTAL_BRAKE_INTEGRAL_GAIN * velocity[0] :
                                         HORIZONTAL_INTEGRAL_GAIN * position[0];
        const float ie = velocity_only ? HORIZONTAL_BRAKE_INTEGRAL_GAIN * velocity[1] :
                                         HORIZONTAL_INTEGRAL_GAIN * position[1];
        state->integral_north_m_s2 = clip(state->integral_north_m_s2 - in * input->step_dt_s,
                                        -HORIZONTAL_MAX_TRIM_ACCEL_M_S2, HORIZONTAL_MAX_TRIM_ACCEL_M_S2);
        state->integral_east_m_s2 = clip(state->integral_east_m_s2 - ie * input->step_dt_s,
                                       -HORIZONTAL_MAX_TRIM_ACCEL_M_S2, HORIZONTAL_MAX_TRIM_ACCEL_M_S2);
    }
}

void horizontal_feedback_tilt(const HorizontalFeedback *state, float yaw_deg,
                               float tilt_rad[2])
{
    const float yaw = yaw_deg * DEG_TO_RAD;
    const float c = cosf(yaw), s = sinf(yaw);
    const float an = state->accel_north_m_s2, ae = state->accel_east_m_s2;
    tilt_rad[1] = clip(atan2f(c*an+s*ae, 9.81f),
                       -HORIZONTAL_MAX_TILT_RAD, HORIZONTAL_MAX_TILT_RAD);
    tilt_rad[0] = clip(atan2f(-s*an+c*ae, 9.81f),
                       -HORIZONTAL_MAX_TILT_RAD, HORIZONTAL_MAX_TILT_RAD);
}
