#ifndef DRONE_POSITION_HOLD_H
#define DRONE_POSITION_HOLD_H

#include "../../sensors/mtf02/mtf02.h"
#include "drone_msp_compat.h"
#include "drone_vertical_estimator.h"
#include "altitude_feedback.h"
#include "horizontal_feedback.h"

#define POSITION_HOLD_ENGAGE_DELAY_MS 100
#define POSITION_HOLD_READY_MS 300
/* Inherited model assumption, not a calibrated Luckfox/MTF/FC delay. */
#define POSITION_HOLD_FLOW_DELAY_MS 37
/* External roll/pitch damping uses delayed FC telemetry, outside BF's rate loop. */
#define POSITION_HOLD_RP_GYRO_DAMPING_MIN 0.20f
#define POSITION_HOLD_RP_GYRO_DAMPING_MAX 0.30f
#define POSITION_HOLD_FLOW_GRACE_MS 300
/* Unresolved/absent range, rather than a confirmed surface step, starts landing. */
#define POSITION_HOLD_HEIGHT_GRACE_MS 1000
#define POSITION_HOLD_LANDING_RATE_M_S ALTITUDE_LANDING_RATE_M_S
#define POSITION_HOLD_ATTITUDE_PREDICTION_MS 40
/* Existing numerical estimate envelope, not calibrated flight limits. */
#define POSITION_HOLD_MAX_POSITION_M 3.0f
#define POSITION_HOLD_MAX_SPEED_M_S 7.0f

typedef enum {
    HOLD_TRACKING, HOLD_FLOW_GRACE, HOLD_ALTITUDE_ONLY, HOLD_RANGE_GRACE,
    HOLD_RAMP_DOWN, HOLD_STOPPED, HOLD_HEIGHT_PREDICTING, HOLD_HEIGHT_UNCERTAIN,
    HOLD_LANDING, HOLD_VELOCITY
} HoldMode;

/* Independent of vertical/landing mode: a bad absolute height reference does
 * not by itself invalidate flow scaled by fresh distance to the current surface. */
typedef enum {
    HOLD_HORIZONTAL_LEVEL, HOLD_HORIZONTAL_POSITION,
    HOLD_HORIZONTAL_GRACE, HOLD_HORIZONTAL_VELOCITY
} HoldHorizontalMode;

typedef struct {
    int active;
    uint64_t engaged_ms;
    uint64_t last_sample_ms;
    float position_north_m;
    float position_east_m;
    float velocity_north_m_s;
    float velocity_east_m_s;
    /* Persistent feedback state belongs to each axis, not temporary copies. */
    HorizontalFeedback horizontal;
    AltitudeFeedback altitude;
    float yaw_hold_deg;
    uint64_t last_range_ms;
    float height_target_m, height_m, vertical_speed_m_s;
    /* Exact flow/gyro pair used by the horizontal estimator, for flight logs. */
    uint64_t flow_used_ms;
    float flow_gyro_rad_s[2];
    float target_tilt_rad[2], requested_rates_rad_s[3];
    float rp_gyro_damping;
    float control_attitude_deg[2], attitude_prediction_ms;
    /* Compass heading tracker for the flow lever-arm correction. */
    float last_yaw_deg;
    uint64_t last_yaw_ms;
    int yaw_seen;
    HoldHorizontalMode horizontal_mode;
    const char *horizontal_reason;
    uint64_t flow_ready_since_ms;
    /* Diagnostic only: missing horizontal feedback does not request descent. */
    uint64_t horizontal_unavailable_since_ms;
    int horizontal_config_fault;
    HoldMode mode;
    const char *reason;
    uint64_t last_step_ms, flow_bad_since_ms, range_bad_since_ms;
    int horizontal_latched, awaiting_flow_entry, range_fault;
    int landing_active, landed;
    uint64_t landing_started_ms, landing_touchdown_since_ms;
    uint64_t landing_range_ms;
    float landing_range_m, landing_hover_force_n, landing_settle_force_n;
    const char *landing_reason;
    /* Vertical force captured on loss of height confidence (excludes tilt). */
    float recovery_thrust_n;
    VerticalEstimator vertical;
} PositionHold;

typedef struct {
    int range_initialized, flow_initialized, hover_bias_valid;
    uint64_t last_range_ms, last_flow_ms;
    uint64_t height_ready_since_ms, flow_ready_since_ms;
    float last_height_m, vertical_speed_m_s;
    float velocity_north_m_s, velocity_east_m_s;
    float learned_hover_bias_m_s2;
    /* Latest flow paired with its delayed gyro interval, without a wait queue. */
    Mtf02Sample matched_flow;
    float matched_gyro_rad_s[2], matched_velocity_m_s[2];
    unsigned flow_pair_rejected;
    uint64_t last_received_flow_ms;
    /* Compass heading tracker for the flow lever-arm correction. */
    float last_yaw_deg;
    uint64_t last_yaw_ms;
    int yaw_seen;
} HoldPrefilter;

typedef struct {
    uint64_t missing_since_ms, ready_since_ms;
    int missing, ready, failed;
} HoldSwitch;

/* 1=hold requested, 0=vision/wait, -1=latched command failure.
 * An active controller handles flow/range degradation itself.
 * Called after all non-visual guards. A healthy hold may clear the old visual
 * loss latch only when target_stable is true. */
int position_hold_select(HoldSwitch *s, uint64_t now, int eligible,
                         int target_present, int target_stable,
                         int sensor_ready, int active);
int position_hold_ready(const Mtf02Sample *sample, uint64_t now,
                        const MspClient *msp, unsigned alignment, float rotation_deg);
int position_hold_height_ready(const Mtf02Sample *sample, uint64_t now, const MspClient *msp);

void position_hold_prefilter_reset(HoldPrefilter *pre);
/* sensor_offset_{forward,left}_m: flow sensor position relative to the body
 * rotation center in body axes (m). Used to remove the w x r lever-arm
 * apparent motion during yaw rotation; (0,0) keeps the legacy co-located
 * estimate unchanged. */
void position_hold_prefilter_observe(HoldPrefilter *pre, const Mtf02Sample *sample,
                                     uint64_t now_ms, const MspClient *msp,
                                     unsigned alignment, float rotation_deg,
                                     float sensor_offset_forward_m,
                                     float sensor_offset_left_m);
void position_hold_apply_prefilter(PositionHold *hold, const HoldPrefilter *pre,
                                   uint64_t now_ms, const MspClient *msp);
void position_hold_sync_prefilter(PositionHold *hold, HoldPrefilter *pre,
                                  const Mtf02Sample *sample, uint64_t now_ms);

void position_hold_reset(PositionHold *hold);
/* Latches a descent while continuing ordinary mapped/safety-checked RC output.
 * Attitude/gyro, FC communications and the output mapping must remain usable. */
void position_hold_request_landing(PositionHold *hold, uint64_t now_ms, const char *reason);
const char *position_hold_mode_name(const PositionHold *hold);
int position_hold_step(PositionHold *hold, const Mtf02Sample *sample,
                       uint64_t now_ms, const MspClient *msp,
                       unsigned alignment, float sensor_rotation_deg,
                       float sensor_offset_forward_m, float sensor_offset_left_m,
                       float rates_rad_s[3]);
int position_hold_step_prefiltered(PositionHold *hold, HoldPrefilter *pre,
                                   const Mtf02Sample *sample, uint64_t now_ms,
                                   const MspClient *msp, unsigned alignment,
                                   float sensor_rotation_deg,
                                   float sensor_offset_forward_m, float sensor_offset_left_m,
                                   float rates_rad_s[3]);

#endif
