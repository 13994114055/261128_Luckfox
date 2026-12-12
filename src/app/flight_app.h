#ifndef LUCKFOX_FLIGHT_APP_H
#define LUCKFOX_FLIGHT_APP_H

#include "flight_runtime.h"
#include "recovery_manager.h"
#include "safety_runtime.h"
#include "sensor_manager.h"
#include "flight_arm.h"
#include "airborne_detector.h"
#include "inverted_fall_detector.h"
#include "miromsp/msp_control_output.h"

typedef struct PositionHoldTask PositionHoldTask;

/* RC numeric units (historically labelled us), not a time delay. */
#define FLIGHT_TAKEOFF_RC_OFFSET 70
#define FLIGHT_LANDING_RC_OFFSET 70
#define FLIGHT_LANDING_BLIND_WAIT_US 3000000ULL
#define FLIGHT_LANDING_RAMP_INTERVAL_US 100000ULL
#define FLIGHT_LANDING_STOP_RC 1000
#define FLIGHT_LANDING_RETRY_HEIGHT_M 0.400f

/* Explicit opt-in USER-ACCEPTED touchdown heuristic, NOT contact proof.
 * All unspecified stability/descent thresholds must be supplied by the app;
 * raw acceleration scale must be verified before hardware enablement. */
typedef struct {
    uint8_t enabled;
    uint64_t descent_confirm_us, stable_confirm_us, max_sample_gap_us;
    uint64_t retry_timeout_us;
    float minimum_descent_m, near_clearance_m, range_increase_tolerance_m;
    float max_angle_deg, angle_change_deg, max_rate_rad_s;
    float accel_one_g_lsb, accel_norm_tolerance_lsb, accel_change_lsb;
    float height_tolerance_m, vertical_speed_tolerance_m_s;
    float position_tolerance_m, horizontal_speed_tolerance_m_s;
} FlightLandingConfig;

typedef enum {
    FLIGHT_LANDING_OFF = 0, FLIGHT_LANDING_DESCENT,
    FLIGHT_LANDING_BLIND_WAIT, FLIGHT_LANDING_RAMP,
    FLIGHT_LANDING_DISARM, FLIGHT_LANDING_STOPPED,
    FLIGHT_LANDING_RETRY_WAIT, FLIGHT_LANDING_RETRY_CLIMB,
    FLIGHT_LANDING_RETRY_BLOCKED,
} FlightLandingState;

typedef struct {
    FlightLandingConfig config;
    FlightLandingState state;
    uint64_t last_tick_us, range_us, descent_since_us, blind_since_us;
    uint64_t last_descent_us;
    uint64_t stable_since_us, attitude_us, gyro_us, accel_us, retry_since_us;
    uint64_t retry_range_us, retry_flow_us;
    uint64_t ramp_sent_us;
    uint64_t stop_sent_us;
    float descent_start_m, descent_start_height_m, last_clearance_m, last_height_m;
    float stable_attitude_deg[3], stable_accel_lsb[3];
    float retry_north_m, retry_east_m;
    uint16_t ramp_rc, selected_rc;
    uint8_t descent_seen, stable_candidate, tick_authorized;
    uint8_t ramp_sent, stop_latched, stop_sent, disarmed_confirmed;
    uint8_t attempted_this_tick, output_selected;
} FlightLanding;

typedef enum {
    FLIGHT_THROTTLE_FEEDBACK = 0,
    FLIGHT_THROTTLE_TAKEOFF,
    FLIGHT_THROTTLE_LANDING,
} FlightThrottlePhase;

typedef enum {
    FLIGHT_IMPACT_OBSERVATION_NONE = 0,
    FLIGHT_IMPACT_OBSERVATION_NEW_LATCH,
    FLIGHT_IMPACT_OBSERVATION_UPDATED_LATCH,
    FLIGHT_IMPACT_OBSERVATION_DUPLICATE,
} FlightImpactObservation;

/* Optional per-call application limits, checked AFTER acquisition but BEFORE
 * the task/safety/send pass. Not flight defaults or a second task iteration. */
typedef struct {
    uint64_t previous_step_us, max_gap_us;
    uint64_t deadline_since_us, deadline_timeout_us; /* timeout0 = no deadline */
    uint8_t has_previous_step;
} FlightAppStepLimits;

typedef struct {
    SensorManager *sensors;
    msp_client_t *msp;
    MspControlOutputConfig output_config;
    FlightArmController arm_controller;
    FlightArmInput arm_input;
    FlightArmOutput arm_output;
    uint8_t arm_enabled;
    /* Per-tick actual FC observation, not arm_output's command state. */
    uint8_t arm_feedback_confirmed;
    uint8_t safety_enabled;
    uint8_t position_hold_recovery_enabled;
    uint8_t airborne;
    /* Once flight is authorized/observed, ordinary faults cannot restore
     * ground DISARM/low-throttle policy. Explicit accepted normal-landing
     * stop and inversion are separate latches, never reset/reflight. */
    uint8_t flight_protection_latched;
    uint8_t landing_requested;
    FlightLanding normal_landing;
    uint8_t blind_takeoff_enabled, blind_takeoff_started, blind_takeoff_consumed;
    uint64_t blind_takeoff_timeout_us, blind_takeoff_since_us;
    float blind_takeoff_max_clearance_m;
    /* Heading at first authorized takeoff-throttle send ATTEMPT, not at
     * later sensor entry/hover. Invalid first observation is never relabelled. */
    float takeoff_heading_deg, step_heading_deg;
    uint8_t takeoff_heading_sampled, takeoff_heading_valid, step_heading_valid;
    /* Explicit application motion ownership through destination settling.
     * Cancellation replaces the old forward target with zero velocity. */
    uint8_t horizontal_motion_active, horizontal_motion_cancelled;
    uint8_t horizontal_motion_cancel_pending;
    uint64_t step_timestamp_us;
    FlightAppStepLimits step_limits;
    uint8_t step_limit_violated;
    FlightThrottlePhase throttle_phase;
    uint16_t hover_throttle_rc;
    uint16_t phase_throttle_rc;
    /* First-stage launch: successful sends alone advance 50 RC/100ms. */
    uint8_t takeoff_ramp_enabled, takeoff_ramp_sent;
    uint16_t takeoff_ramp_rc;
    uint64_t takeoff_ramp_sent_us;
    uint16_t last_sent_throttle_rc;
    uint64_t last_sent_throttle_timestamp_us;
    /* Fractional feedback slew state; update only after a successful send. */
    float feedback_throttle_rc;
    uint8_t feedback_throttle_initialized;
    uint8_t hover_throttle_valid;
    uint8_t phase_throttle_valid;
    uint8_t hover_sample_available;
    /* Qualified by the application at confirm_hover, never auto-detected.
     * Landing may reuse XY only while this position target is unchanged. */
    uint8_t landing_hold_confirmed;
    float landing_hold_north_m, landing_hold_east_m;
    uint8_t airborne_detection_enabled;
    uint8_t inverted_fall_enabled;
    uint8_t inverted_fall_disarm_latched;
    /* Identity of the latest already-decoded FC-side impact latch. */
    uint8_t impact_cursor_initialized;
    uint32_t impact_boot_id;
    uint32_t impact_latch_id;
    uint32_t impact_event_seq;
    InvertedFallDetector inverted_fall_detector;
    InvertedFallOutput inverted_fall_output;
    AirborneConfig airborne_config;
    AirborneDetector airborne_detector;
    AirborneOutput airborne_output;
    FlightRuntime runtime;
    SafetyRuntime safety;
    void *flow_serial_reopen_context;
    int (*reopen_flow_serial)(void *context);
} FlightApp;

/* Bind already-initialized hardware owners, a task, and explicit RC mapping.
 * This function does not open devices or change FC configuration. */
int flight_app_init(FlightApp *app,
                    SensorManager *sensors,
                    msp_client_t *msp,
                    const MissionTask *task,
                    const MspControlOutputConfig *output_config);

/* -7 means flight is protected but no valid control was sent. Landing was
 * requested, NOT executed; no invented throttle/DISARM/cached frame is sent.
 * Other negative errors remain visible even if safety sent a replacement.
 * Bound position task without usable height/XY may use safety-selected level
 * ANGLE/zero-yaw/frozen hover-70 while posture/MSP remain fresh/stable and
 * fresh FC feedback still confirms armed.
 * This is open-loop descent, not position/rate/touchdown confirmation; missing
 * snapshot, posture, link or baseline still has no invented fallback output.
 * Four-channel flight output omits CH5: this is not verified FC ARM release. */
int flight_app_step(FlightApp *app,
                    uint64_t now_us,
                    MissionStepOutput *output);
/* Same single tick with optional mission-owned cadence/stage deadline.
 * Blocking acquisition counts toward limits; violation requests persistent
 * landing/cancels motion before task execution, never stops motors for an
 * ordinary fault. Returns -8 if violated with no underlying error. Existing
 * stop latches/inversion retain priority. Limits are copied for THIS call.
 * now_us remains entry; app.step_timestamp_us is validated observation time
 * on successful read. Guard/ARM/task/safety/RC timing all use that time. */
int flight_app_step_with_limits(FlightApp *app, uint64_t now_us,
                                const FlightAppStepLimits *limits,
                                MissionStepOutput *output);

/* Application-owned stage selection only: no ARM, device IO, ground-blind-zone
 * control, trajectory or automatic height transition is created here.
 * Supply an explicit initial hover RC estimate; reserve both +/-70 within the
 * configured throttle range (landing must remain strictly above minimum).
 * Requires explicitly enabled SensorManager ARM feedback polling and nonzero
 * safety MSP age policy. Ground throttle is held low until actual armed=1 is
 * fresh; once flight is protected, missing/unarmed feedback requests landing
 * and never restores ground-low/DISARM/re-ARM. Other permission checks remain.
 * Binds nominal controller support force to this RC, retaining legacy slope.
 * This is not force calibration or permission to launch with invalid sensors.
 */
int flight_app_begin_takeoff(FlightApp *app, uint16_t initial_hover_rc);
/* Explicit opt-in extension for the known inactive PositionHoldTask's initial
 * entry wait. ANGLE only; same original ARM/safety/airborne/inversion setup.
 * At qualified posture/link, issue low-throttle ARM handshake until FC ARM
 * confirms; then fresh level/zero-yaw +70, never fake range or XY. Deadline
 * starts BEFORE the first authorized flight send attempt (also on failure).
 * timeout_us is explicit, no flight default; max_clearance_m is a corrected
 * sensor vertical clearance ceiling over the original takeoff plane. Fresh
 * range reaching it BEFORE combined entry requests landing, not more climb.
 * First combined entry consumes the window forever; later faults cannot
 * reenter it. Neither this function nor a timeout certifies flight/landing.
 * Call instead of begin_takeoff, then enable task's once-only entry wait. */
int flight_app_begin_blind_takeoff(FlightApp *app, uint16_t initial_hover_rc,
                                  uint64_t timeout_us, float max_clearance_m);
/* Caller decides when target height is reached; confirmed airborne required. */
int flight_app_finish_takeoff(FlightApp *app);
/* Caller certifies stable hover AFTER a successful feedback-phase step.
 * Capture only its transmitted numeric throttle, not a cached control frame.
 * The known PositionHoldTask additionally records its unchanged XY anchor. */
int flight_app_confirm_hover(FlightApp *app);
/* Only after a successfully confirmed stationary hover of the bound task.
 * Safety takeover/landing cancels motion before forwarding a computed moving
 * command; no automatic resume. End only after destination hover confirmation.
 * Cancellation is a brake REQUEST, not proof of stopping or position hold. */
int flight_app_begin_horizontal_motion(FlightApp *app);
int flight_app_finish_horizontal_motion(FlightApp *app);
/* Persistent request; capture fixed hover_rc-70 once. Without a qualified
 * baseline/current control this remains request-only, not a landing claim.
 * Attitude recovery and the inverted-stop exception retain higher priority. */
void flight_app_request_landing(FlightApp *app);

/* Configure before launch; disabled by default. Requires current explicit
 * Micolink (60,22) calibration and RC minimum 1000. Does not read/validate
 * hardware IMU scale or grant device/ARM/flight permission. */
int flight_app_configure_landing(FlightApp *app, const FlightLandingConfig *config);

/* Bind the platform operation used to service a safety-layer UART-reopen
 * request. This reopens the host serial device; it does not reset the sensor. */
void flight_app_set_flow_serial_reopen(FlightApp *app,
                                 int (*reopen_flow_serial)(void *context),
                                 void *context);

/* Convenience binding for the SensorManager already owned by FlightApp. */
void flight_app_bind_sensor_flow_serial_reopen(FlightApp *app);

/* Enable autonomous ARM/DISARM arbitration. This requires MSP output with
 * throttle and CH5 enabled; it does not open devices or change FC config.
 * Ground-only; cannot reset the in-flight or inverted-stop latches. Throttle
 * release additionally requires fresh actual ARM feedback and safety MSP age
 * policy. Explicitly enable SensorManager ARM polling before takeoff. */
int flight_app_enable_arm(FlightApp *app,
                          const FlightArmConfig *config);

/* Ground ARM inputs. In flight, health/authorization loss or manual_stop
 * requests landing, NOT motor stop. Receiver-owned kill remains on the FC. */
void flight_app_set_arm_input(FlightApp *app,
                              const FlightArmInput *input);

/* Execute only the provider-side action requested by RecoveryManager. */
int flight_app_apply_recovery(FlightApp *app,
                              const RecoveryOutput *recovery);

/* Enable the shared per-tick safety monitor. Policies and the initial MSP
 * link observation must be supplied by the platform/application. */
int flight_app_enable_safety(FlightApp *app,
                             const SafetyRuntimeConfig *config);
/* Allow the active PositionHoldTask's freshly computed control to pass through
 * SafetyRuntime while airborne recovery is pausing the task's normal output.
 * This does not create a new controller; the MissionTask must be the existing
 * position_hold_task implementation and produce valid thrust/control. */
int flight_app_enable_position_hold_recovery(FlightApp *app,
                                             PositionHoldTask *task);

/* Deliver one already-decoded FC impact status to the safety boundary.
 * This does not read MSP, send ACKs, or classify the physical source. */
int flight_app_report_impact_event(FlightApp *app,
                                   uint8_t pending,
                                   uint8_t detector_latched,
                                   uint32_t boot_id,
                                   uint32_t latch_id,
                                   uint32_t event_seq,
                                   ImpactSource source,
                                   FlightImpactObservation *observation);
void flight_app_set_msp_health(FlightApp *app,
                               const HealthSourceInput *msp_health);
/* airborne=0 cannot clear a previously observed airborne state. Explicit
 * normal landing never resets these guards or authorizes a second takeoff. */
void flight_app_set_aircraft_state(FlightApp *app,
                                   uint8_t airborne,
                                   uint8_t position_hold_available);
const RecoveryOutput *flight_app_recovery_output(const FlightApp *app);

/* Enable range-based takeoff detection. The configured number of distinct
 * samples must be valid, fresh, and meet the safety runtime's range-quality
 * minimum; excessive sample gaps restart the candidate. */
int flight_app_enable_airborne_detection(FlightApp *app,
                                         const AirborneConfig *config);

/* Enable the fixed >90deg/0.6s inverted-flight disarm exception. ARM/CH5 and the
 * safety runtime must already be enabled so the guard can use fresh attitude
 * and force DISARM. After stop, inspection_required is raised after 6s; this
 * requests hardware + fresh attitude checks, never certifies touchdown or
 * rearms. Re-enabling cannot clear a stop latch. */
int flight_app_enable_inverted_fall(FlightApp *app);

#endif
