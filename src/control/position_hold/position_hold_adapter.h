#ifndef LUCKFOX_POSITION_HOLD_ADAPTER_H
#define LUCKFOX_POSITION_HOLD_ADAPTER_H

#include "flight_interfaces.h"
#include "drone_position_hold_core.h"

/* Compatibility composition of the existing height and horizontal loops.
 * The wrapper converts snapshots/output; the core coordinates estimators and
 * calls altitude_feedback/horizontal_feedback separately. Current hardware
 * flight behavior is not established by the legacy controller's provenance. */
typedef struct {
    PositionHold core;
    int initialized;
    float takeoff_clearance_m;
    int takeoff_reference_set;
    /* Flow sensor mount offset from the body rotation center (body axes, m).
     * Frozen once the core is active; (0,0) keeps the co-located estimate. */
    float flow_offset_forward_m, flow_offset_left_m;
    int flow_offset_set;
    /* Mission-commanded intentional yaw maneuver (rad/s). Per-tick semantics:
     * consumed by the next controller step; the mission re-asserts each tick.
     * yaw_rate_last_* reports what the last step actually commanded. */
    float yaw_rate_command_rad_s;
    uint8_t yaw_rate_command_valid;
    float yaw_rate_last_dps;
} PositionHoldController;

/* Readback, not a new observation or a sensor-validity guarantee. Signed
 * heights use the vehicle's takeoff pose as zero; ground uses the takeoff
 * surface as zero. Therefore height = ground + clearance - takeoff_clearance.
 * estimate_mode retains the existing prediction/uncertainty indication. */
typedef struct {
    float height_above_takeoff_m, target_above_takeoff_m;
    float ground_above_takeoff_m, vertical_speed_m_s;
    VerticalMode estimate_mode;
} PositionHoldHeightState;

void position_hold_controller_reset(PositionHoldController *controller);

/* Read-only first-entry check for an application that requires BOTH Z and
 * XY. Reuses the existing core readiness/flow-gyro matching; does not start a
 * controller, fabricate range/velocity, or authorize launch. Unlike legacy
 * altitude-only entry, missing/invalid flow must wait rather than latch XY
 * off. Zero means not ready; this is not proof of airborne/stable flight. */
int position_hold_controller_entry_ready(const SensorSnapshot *snapshot,
                                          uint64_t now_us);

/* Task/application-owned horizontal target. POSITION uses metres from the
 * retained entry anchor; VELOCITY uses m/s, both in existing estimator N/E
 * axes, not body axes or georeferenced navigation. No implicit anchor/trim/Z
 * reset, heading change, trajectory, IO or authorization. Zero velocity only
 * brakes; caller must explicitly choose a position target to return/hold.
 * Requires active qualified horizontal control, no landing/range fault/latch.
 * Bounds reuse the numerical estimate envelope: |N/E position|<=3m or speed
 * magnitude<=7m/s; these are NOT safe/calibrated flight recommendations.
 * Targets persist until changed/reset, but are ignored during degradation
 * and landing. Caller owns expiry, safety/recovery cancellation and mission
 * limits; the existing recovery bridge does not cancel movement targets. */
int position_hold_controller_set_horizontal_target(PositionHoldController *controller,
                                                    HorizontalTarget target);

/* Set once before control entry. Caller supplies an admitted, tilt-corrected
 * sensor-to-ground clearance at the vehicle's takeoff pose, or an explicitly
 * calibrated equivalent. Finite 0..5.8m is a coordinate bound, not sensor
 * admission: this does NOT certify a blind-zone range sample. No IO/ARM.
 * First control entry must still be over that same takeoff surface; entry
 * after crossing unobserved terrain cannot recover its elevation. Reset
 * clears this reference; failed setters leave all state unchanged. */
int position_hold_controller_set_takeoff_reference(PositionHoldController *controller,
                                                   float takeoff_clearance_m);

/* Flow sensor mount offset from the body rotation center, in body axes
 * (forward/left positive, metres). Set once before control entry; rejects
 * nonfinite or |component| > 0.5m. Used to remove the w x r lever-arm
 * apparent translation during yaw rotation; (0,0) is the legacy co-located
 * estimate. This is a geometry input, not a calibration certificate. */
int position_hold_controller_set_flow_offset(PositionHoldController *controller,
                                             float offset_forward_m,
                                             float offset_left_m);

/* Mission-commanded intentional yaw maneuver rate (rad/s, body yaw sign).
 * Per-tick command: valid for exactly the next controller step, then
 * consumed; the mission re-asserts it every tick while the maneuver lasts.
 * While valid it replaces the controller's internal heading-hold yaw rate
 * in the ControlIntent and is reported as commanded_yaw_rate_dps so the
 * safety layer widens ONLY the yaw-axis stability limit. Roll/pitch control
 * and all position/altitude loops keep running. |rate| <= 4 rad/s. */
int position_hold_controller_set_yaw_rate(PositionHoldController *controller,
                                          float rate_rad_s,
                                          uint8_t valid);

/* Relative-height target converted to the unchanged estimator coordinates.
 * Requires explicit takeoff reference and active nonlanding controller;
 * converted target must satisfy existing 0.08..5.8m limits. No XY reset.
 * Task/application owns trajectory, flight direction and authorization. */
int position_hold_controller_set_takeoff_height_target(PositionHoldController *controller,
                                                       float height_above_takeoff_m);

/* Explicit app-owned landing retry, not generic fault reset. Only the expected
 * height_reference_landing blind loss may be cleared, with fresh qualified
 * range/flow, TRACKING and locked destination ground. Retains takeoff/ground,
 * estimators and integrals; anchors XY at its current local estimate (blind
 * displacement is unknown). Other latched faults remain non-recoverable. */
int position_hold_controller_retry_landing(PositionHoldController *controller,
    const SensorSnapshot *snapshot, uint64_t now_us, float height_above_takeoff_m);

/* Requires reference and initialized active estimator. Failure does not
 * modify output. Does not replace freshness/validity checks before control. */
int position_hold_controller_height_state(const PositionHoldController *controller,
                                          PositionHoldHeightState *state);

/* Set the reference of an already-active height controller, in the same
 * estimator frame as core.height_m (not raw clearance). This legacy entry
 * captures current range; use the explicit takeoff APIs for takeoff-relative
 * targets/readback. This legacy setter keeps its original coordinate frame.
 * Bounds match the existing capture
 * range (0.08..5.8 m), not a recommended flight envelope. No reset of the
 * horizontal anchor or integral. Rejected during landing/range fault.
 * Caller owns trajectory shaping and flight authorization; no ground launch. */
int position_hold_controller_set_height_target(PositionHoldController *controller,
                                               float height_m);

/* Return 0 when an output was produced, -1 when sensor freshness/validity
 * prevents safe control output. now_us is the common snapshot clock.
 * Requires explicit attitude/gyro source stamps (not packet fallback),
 * nonfuture ages <=200/150ms and finite canonical gyro_rad_s <=30 rad/s.
 * Legacy gyro_dps is never substituted. These existing bounds are admission
 * guards, not proof of calibrated axes, sample timing or flight suitability.
 * Nonempty gyro history must fit both buffers, have nonzero strictly ordered
 * nonfuture stamps ending at gyro_timestamp_us, and finite bounded XYZ rates.
 * Malformed history rejects the entire output; it is never trimmed/repaired.
 * Empty history retains legacy mock behavior, not verified dynamic matching. */
int position_hold_controller_step(PositionHoldController *controller,
                                  const SensorSnapshot *snapshot,
                                  uint64_t now_us,
                                  ControlIntent *intent);

/* Request the core's latched landing/recovery path. */
void position_hold_controller_request_landing(PositionHoldController *controller,
                                              uint64_t now_us,
                                              const char *reason);

const PositionHold *position_hold_controller_state(
    const PositionHoldController *controller);

#endif
