#include "altitude_feedback.h"
#include "drone_flight_constants.h"

#include <math.h>

#define GRAVITY_M_S2 9.81f

static float clip(float value, float lower, float upper)
{
    return fminf(upper, fmaxf(lower, value));
}

void altitude_feedback_step(AltitudeFeedback *state,
                             const AltitudeFeedbackInput *input)
{
    /* Height -> vertical speed -> acceleration. Integral units are m/s^2:
     * learn a bounded hover bias rather than a tiny position integral. */
    state->target_speed_m_s = clip(2.0f * (input->target_height_m - input->height_m), -0.6f, 0.8f);
    if (input->landing)
        state->target_speed_m_s = clip(state->target_speed_m_s,
                                      -ALTITUDE_LANDING_RATE_M_S, 0.0f);
    float speed_error = state->target_speed_m_s - input->speed_m_s;
    if (input->predicting) {
        state->target_speed_m_s = input->landing ? -ALTITUDE_LANDING_RATE_M_S : 0.0f;
        speed_error = 0.0f;
    }
    float p_acc = 5.0f * speed_error;
    float force_limit = FLIGHT_MAX_THRUST_N;
    if (isfinite(input->battery_volts) && input->battery_volts > 0.0f)
        force_limit = fminf(force_limit, FLIGHT_MAX_THRUST_N * powf(input->battery_volts / 3.5f, 2.0f));
    float az_max = fminf(6.0f, force_limit * input->vertical_cos / FLIGHT_MASS_KG - GRAVITY_M_S2);
    if (!input->predicting && input->correction_dt_s > 0.0f) {
        float bias = clip(state->integral_m_s2 + 3.0f * speed_error * input->correction_dt_s, -3.5f, 4.0f);
        if ((p_acc + bias <= az_max || speed_error < 0.0f) &&
            (p_acc + bias >= -4.0f || speed_error > 0.0f))
            state->integral_m_s2 = bias;
    }
    float az = clip(p_acc + state->integral_m_s2, -4.0f, az_max);
    float wanted = clip((input->predicting ? input->recovery_force_n :
                         FLIGHT_MASS_KG * (GRAVITY_M_S2 + az)) / input->vertical_cos, 0.0f, force_limit);
    if (input->landing && input->predicting) {
        /* No vertical observation: a bounded 6% support reduction is an
         * open-loop descent fallback, never a measured descent-rate claim. */
        float blend = clip(input->landing_elapsed_s, 0.0f, 1.0f);
        wanted = clip(input->landing_hover_force_n * (1.0f - 0.06f * blend) / input->vertical_cos,
                      0.0f, force_limit);
    }
    if (input->landing && input->touchdown_settling)
        wanted = fminf(wanted, input->landing_settle_force_n / input->vertical_cos);
    if (input->landed) wanted = 0.0f;
    float next = input->step_dt_s > 0.0f ?
                 clip(wanted,
                      state->thrust_n - ALTITUDE_THRUST_SLEW_DOWN_N_S * input->step_dt_s,
                      state->thrust_n + ALTITUDE_THRUST_SLEW_UP_N_S * input->step_dt_s) :
                 state->thrust_n;
    state->limited = input->predicting || fabsf(az - p_acc - state->integral_m_s2) > 1e-5f ||
                           fabsf(next - wanted) > 1e-5f;
    state->thrust_n = next;
}
