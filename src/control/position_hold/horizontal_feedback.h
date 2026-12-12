#ifndef LUCKFOX_HORIZONTAL_FEEDBACK_H
#define LUCKFOX_HORIZONTAL_FEEDBACK_H

/* 2026-12-10 flight 2-3: legacy gains 1.3/2.4 caused marginally stable
 * oscillation (±5° roll growing over 2s, then yaw coupling crash).
 * Halved for stability at 50ms loop rate. Softer hold but convergent. */
#define HORIZONTAL_POSITION_GAIN 0.6f
#define HORIZONTAL_VELOCITY_GAIN 1.2f
#define HORIZONTAL_MAX_ACCEL_M_S2 1.5f
#define HORIZONTAL_BRAKE_MAX_ACCEL_M_S2 1.0f

typedef enum {
    HORIZONTAL_TARGET_POSITION = 0,
    HORIZONTAL_TARGET_VELOCITY
} HorizontalTargetMode;

typedef struct {
    HorizontalTargetMode mode;
    /* Retained estimator north/east frame: metres from entry anchor in
     * POSITION mode, m/s in VELOCITY mode. Not body-forward/right commands. */
    float north, east;
} HorizontalTarget;

typedef struct {
    HorizontalTarget target;
    float integral_north_m_s2, integral_east_m_s2;
    float accel_north_m_s2, accel_east_m_s2;
} HorizontalFeedback;

typedef struct {
    /* Relative to the retained entry anchor, not absolute world coordinates. */
    float position_north_m, position_east_m;
    float velocity_north_m_s, velocity_east_m_s;
    float step_dt_s;
    /* Coordinator admits the task target only with qualified feedback.
     * False selects legacy origin/zero-velocity fallback, not stale motion. */
    int track_target;
    int feedback_available, hold_position, braking, level_required, landed;
    /* Existing landing policy may reduce tilt near the surface; normally 1. */
    float landing_scale;
} HorizontalFeedbackInput;

/* Numerical feedback only; finite admitted estimates/target/dt, valid target
 * mode and scale in [0,1]. Coordinator selects hold_position for position
 * tracking, clears it for velocity tracking and fallback braking.
 * No height target, vertical integral, thrust, ARM or transport ownership. */
void horizontal_feedback_step(HorizontalFeedback *state,
                               const HorizontalFeedbackInput *input);

/* Update trim only for a new admitted flow sample. Caller owns freshness,
 * requalification and near-ground policy; step_dt_s is this sample's dt,
 * not necessarily the control-loop dt. No estimate or target is reset. */
void horizontal_feedback_integrate(HorizontalFeedback *state,
                                    const HorizontalFeedbackInput *input);

/* Convert horizontal acceleration to absolute ANGLE roll/pitch targets.
 * Same legacy yaw convention and tilt bounds; no attitude inner loop. */
void horizontal_feedback_tilt(const HorizontalFeedback *state, float yaw_deg,
                               float tilt_rad[2]);

#endif
