#ifndef LUCKFOX_ALTITUDE_CONTROLLER_H
#define LUCKFOX_ALTITUDE_CONTROLLER_H

#include "flight_interfaces.h"
#include "altitude_feedback.h"
#include "drone_vertical_estimator.h"

/* Independent Z loop. Task/application supplies the takeoff reference before
 * entry and owns goals, trajectory, mode selection, ARM and fault handling.
 * Same range-only estimator and feedback as the compatibility XY/Z core.
 * This is not a takeoff/landing state machine or an automatic mode fallback. */
typedef struct {
    VerticalEstimator vertical;
    AltitudeFeedback feedback;
    float takeoff_clearance_m, target_height_m, recovery_force_n;
    uint64_t last_step_us;
    int reference_set, active, predicting;
} AltitudeController;

typedef struct {
    uint64_t timestamp_us;
    float thrust_n;
    uint8_t valid;
} AltitudeControlOutput;

void altitude_controller_reset(AltitudeController *controller);
/* One-time before entry; finite 0..5.8m. Supplied/calibrated clearance is NOT
 * automatically certified as a valid ground-blind-zone sensor reading.
 * First control entry must be above the original takeoff surface. */
int altitude_controller_set_takeoff_reference(AltitudeController *controller,
                                              float clearance_m);
/* Active only. Relative to takeoff pose, internally shifted by clearance.
 * Converted target uses inherited 0.08..5.8m bounds, not a flight envelope. */
int altitude_controller_set_height_target(AltitudeController *controller,
                                          float above_takeoff_m);
/* Read only roll/pitch + their source stamp, range + its own source stamp.
 * No gyro/history, acceleration or flow validity is consumed or modified.
 * Attitude <=200ms, range <=100ms/80..6000mm/nonzero quality/valid flag;
 * actual total tilt <=25deg, forward control gap <=100ms. Entry captures
 * current height, not zero. Estimator timing remains inherited milliseconds;
 * feedback dt uses the caller's microsecond control clock.
 * Temporary range loss/terrain candidate: existing bounded force prediction;
 * VERTICAL_UNCERTAIN/control gap/bad attitude: invalid output and -1, no ARM
 * command, no automatic descent/disarm. Caller MUST handle airborne failure.
 * Failure can advance estimator state; output is always cleared on failure. */
int altitude_controller_step(AltitudeController *controller,
                              const SensorSnapshot *snapshot, uint64_t now_us,
                              AltitudeControlOutput *output);

/* Combine two same-tick sources without letting either overwrite the other.
 * Task-supplied ANGLE roll/pitch (each <=10deg), yaw rate <=0.5rad/s; values
 * and thrust finite, nonnegative thrust, both timestamps exactly now_us.
 * Uses existing numerical bounds, not hardware calibration. Reject a task
 * intent containing thrust, RC throttle, ARM or nonzero legacy RP/rates.
 * Copies ONLY explicit ANGLE targets/yaw rate and this Z thrust; output has
 * no ARM/throttle fields. Inputs/output must not alias. No IO or authorization.
 * This does not generate XY targets, certify their origin or recover attitude. */
int altitude_control_compose(const AltitudeControlOutput *altitude,
                              const ControlIntent *attitude, uint64_t now_us,
                              ControlIntent *output);

#endif
