#ifndef LUCKFOX_TAKEOFF_HOVER_MISSION_H
#define LUCKFOX_TAKEOFF_HOVER_MISSION_H

#include "flight_app.h"
#include "../mission/position_hold_task.h"

/* User's first-stage acceptance target above the takeoff pose, not AGL.
 * Not an implicit default for other callers; set config.target_height_m. */
#define FIRST_STAGE_TAKEOFF_HEIGHT_M 0.400f
#define FIRST_STAGE_FORWARD_DISTANCE_M 1.000f

typedef enum {
    TAKEOFF_HOVER_WAIT_CONTROL = 0,
    TAKEOFF_HOVER_CLIMB,
    TAKEOFF_HOVER_SETTLING,
    TAKEOFF_HOVER_HOVERING,
    TAKEOFF_HOVER_LANDING,
    TAKEOFF_HOVER_INTERRUPTED,
    TAKEOFF_HOVER_BLIND_CLIMB,
    TAKEOFF_HOVER_FORWARD,
    TAKEOFF_HOVER_DESTINATION_SETTLING,
    TAKEOFF_HOVER_DESTINATION_HOVERING,
    TAKEOFF_HOVER_DONE,
    /* Appended (not inserted) so existing CSV phase numbers stay comparable.
     * Runs between hover dwell completion and the forward leg. */
    TAKEOFF_HOVER_SPIN,
} TakeoffHoverPhase;

/* Application choices, deliberately no flight defaults. Height is relative to
 * the explicit takeoff-pose reference, never raw clearance over terrain. */
typedef struct {
    uint16_t calibrated_hover_rc; /* Legacy name: explicit initial RC estimate,
                                  * not necessarily measured calibration. */
    float target_height_m, height_tolerance_m;
    float vertical_speed_tolerance_m_s;
    float position_tolerance_m, horizontal_speed_tolerance_m_s;
    uint64_t stable_confirm_us, hover_duration_us;
    uint64_t takeoff_timeout_us; /* From first protected/authorized climb tick. */
    uint64_t max_observation_gap_us; /* <= existing controller's 100ms limit. */
    /* Explicit opt-in bounded initial posture-only launch; 0 preserves old
     * no-flight entry wait. Must be <= takeoff_timeout_us when enabled.
     * No default duration: mock test values are NOT flight tuning. */
    uint64_t blind_takeoff_timeout_us;
    /* Optional application-owned forward leg; distance=0 preserves old hover
     * then landing sequence. All other forward fields must then be zero.
     * Along heading captured at first authorized takeoff-throttle attempt.
     * Speed bounds POSITION TARGET ramp, NOT measured aircraft speed.
     * Explicit lag bound stops a growing pursuit error; no flight defaults.
     * Deadline includes forward leg + destination settling/hover dwell.
     * Origin and destination both use hover_duration_us for stable dwell. */
    float forward_distance_m, forward_target_speed_m_s;
    float forward_max_tracking_error_m;
    uint64_t forward_timeout_us;
    /* Optional mission-commanded 360 degree yaw spin after hover dwell and
     * before the forward leg. rate=0 disables the phase entirely (then the
     * other spin fields must be zero). Signed rate: sign selects direction,
     * |rate| must be within 30..180 dps; not a calibrated flight value.
     * heading tolerance closes on the latched takeoff heading; timeout
     * interrupts into the ordinary landing request path. Requires a nonzero
     * forward leg in this mission shape. The spin is an intentional yaw
     * maneuver: the safety layer widens ONLY the yaw-axis stability rate
     * limit while it runs; roll/pitch and impact evidence are unchanged. */
    float spin_rate_dps;
    float spin_heading_tolerance_deg;
    uint64_t spin_timeout_us;
    /* Flow sensor mount offset from the body rotation center, applied to the
     * bound controller at start (body axes, m, forward/left positive; a
     * rear mount has negative forward). (0,0) keeps the legacy co-located
     * flow estimate. Geometry input, not a calibration certificate. */
    float flow_offset_forward_m, flow_offset_left_m;
    FlightLandingConfig landing; /* All-zero preserves legacy request-only. */
} TakeoffHoverConfig;

typedef struct {
    FlightApp *app;
    PositionHoldTask *hold;
    TakeoffHoverConfig config;
    TakeoffHoverPhase phase;
    uint64_t last_step_us, stable_since_us, hover_since_us;
    uint64_t climb_since_us;
    uint64_t last_range_ms, last_flow_ms;
    uint8_t started, stepped, target_set, stable_candidate, climb_started;
    uint8_t forward_started;
    uint64_t forward_since_us, forward_range_ms, forward_flow_ms;
    float forward_north, forward_east, forward_progress_m;
    float expected_north_m, expected_east_m;
    /* Spin phase state: wrap-aware accumulated compass heading since spin
     * entry (degrees, signed by observed direction), last heading sample. */
    uint64_t spin_since_us;
    float spin_last_heading_deg, spin_accumulated_deg;
    uint8_t spin_heading_seen;
} TakeoffHoverMission;

/* Bind to the already initialized app's existing PositionHoldTask/recovery
 * binding. Requires its explicit takeoff reference, inactive controller and
 * fixed origin POSITION(0,0). Requires explicit
 * sensor_manager_enable_arm_feedback(..., 1) before start; ARM command state
 * alone never releases takeoff throttle. Does not reset the controller, set
 * ARM inputs, open devices, or run a second Z loop. With explicit nonzero
 * blind_takeoff_timeout_us, FlightApp may produce qualified level/zero-yaw
 * +70 until combined entry; otherwise old no-flight wait is preserved.
 * Missing flow with fresh range at target minus tolerance aborts blind climb.
 * Init requires a zero-initialized mission; single-use, no automatic restart. */
int takeoff_hover_mission_start(TakeoffHoverMission *mission, FlightApp *app,
                                PositionHoldTask *hold,
                                const TakeoffHoverConfig *config);

/* Call instead of flight_app_step: exactly one app/safety/send pass per tick.
 * now_us is call entry; admitted acquisition completion drives observation
 * age, stage clocks/dt and pre-send cadence/deadline checks. Source timestamps
 * are unchanged. Invalid/regressing completion is a failed tick, not a sample.
 * Evaluate admitted observations AFTER sending; target changes affect NEXT
 * tick. Forward deadline/target-ownership checks run before sending; safety
 * drops the computed moving command on same-tick cancellation.
 * A failed app tick remains visible and ends normal sequencing, but following
 * calls still run FlightApp so landing/recovery/inversion are not starved.
 * -8 reports interrupted normal sequencing when no underlying app error is
 * present. Duplicate/backward/too-large time gaps or takeoff timeout also
 * interrupt and request landing. Explicit landing.enabled opts into the
 * user-accepted descending-to-blind +3s/IMU heuristic and 100ms/-70 ramp;
 * this is NOT reliable contact proof. Otherwise no timeout permits motor stop.
 * DONE additionally requires successful stop submission then fresh actual
 * FC disarmed feedback. Retry returns to ORIGINAL takeoff+400mm with original
 * controller, never relaunches/re-ARMs or repeats the forward leg. */
int takeoff_hover_mission_step(TakeoffHoverMission *mission, uint64_t now_us,
                               MissionStepOutput *output);

#endif
