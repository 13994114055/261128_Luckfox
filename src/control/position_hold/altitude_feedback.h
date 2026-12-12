#ifndef LUCKFOX_ALTITUDE_FEEDBACK_H
#define LUCKFOX_ALTITUDE_FEEDBACK_H

#define ALTITUDE_LANDING_RATE_M_S 0.25f
#define ALTITUDE_THRUST_SLEW_DOWN_N_S 2.5f
#define ALTITUDE_THRUST_SLEW_UP_N_S 3.5f

/* Vertical feedback only. Caller supplies admitted estimates, timing and
 * landing policy. No flow, horizontal target, gyro, ARM or transport input.
 * Model constants/gains retain legacy values; not current-aircraft tuning. */
typedef struct {
    float integral_m_s2;
    float thrust_n;
    float target_speed_m_s;
    int limited;
} AltitudeFeedback;

typedef struct {
    float target_height_m, height_m, speed_m_s;
    float vertical_cos, correction_dt_s, step_dt_s;
    float battery_volts;
    int predicting, landing, landed;
    float recovery_force_n, landing_hover_force_n, landing_settle_force_n;
    float landing_elapsed_s;
    int touchdown_settling;
} AltitudeFeedbackInput;

/* Numerical feedback step; requires finite admitted inputs, vertical_cos>0,
 * nonnegative dt. Mutates only this vertical state. thrust_n is total thrust
 * including tilt compensation, not an RC value or measured acceleration. */
void altitude_feedback_step(AltitudeFeedback *state,
                             const AltitudeFeedbackInput *input);

#endif
