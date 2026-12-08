#ifndef LUCKFOX_MIDTERM_ASSESSMENT_TYPES_H
#define LUCKFOX_MIDTERM_ASSESSMENT_TYPES_H
#include "target_search.h"

#define MIDTERM_ASSESSMENT_DURATION_US 60000000ULL

typedef enum { MA_SCENE_ONE = 1, MA_SCENE_TWO = 2 } MidtermScene;
typedef enum { MA_ORIGIN_FIXED, MA_ORIGIN_HANGAR, MA_ORIGIN_FIELD } MidtermOrigin;
typedef enum {
    MA_IDLE, MA_PREFLIGHT, MA_TAKEOFF, MA_DEPARTURE, MA_PREPARE, MA_ALIGN,
    MA_SEARCH, MA_EXECUTION, MA_SUSPENDED, MA_RELEASE, MA_RETURN, MA_LAND,
    MA_SAFE_FINISH, MA_COMPLETE, MA_FAILED
} MidtermPhase;
typedef enum {
    MA_ACTION_NONE, MA_ACTION_PREFLIGHT, MA_ACTION_TAKEOFF, MA_ACTION_DEPARTURE,
    MA_ACTION_PREPARE, MA_ACTION_ALIGN, MA_ACTION_RELEASE, MA_ACTION_RETURN,
    MA_ACTION_LAND_IN_PLACE, MA_ACTION_LAND_HANGAR, MA_ACTION_SAFE_FINISH
} MidtermAction;
typedef enum { MA_FEEDBACK_NONE, MA_FEEDBACK_RUNNING, MA_FEEDBACK_COMPLETE,
               MA_FEEDBACK_FAILED } MidtermFeedbackStatus;
typedef enum {
    MA_REASON_NONE, MA_REASON_FINISHED, MA_REASON_CANCELLED, MA_REASON_TIME,
    MA_REASON_BUDGET, MA_REASON_DEPENDENCY, MA_REASON_SEARCH_EXHAUSTED,
    MA_REASON_REFERENCE, MA_REASON_CLOCK, MA_REASON_CONFIG
} MidtermReason;

/* Geometry is scene input to navigation/execution, never a pitch command or an
 * executable trajectory. Heights are relative to the fixed scene ground origin. */
typedef struct {
    MidtermScene scene;
    float target_center_m[3], outward_normal[3], entry_direction[3];
    float plane_angle_deg, entry_elevation_deg, judgement_x_m;
} MidtermGeometry;

/* Every action is a request to the shared scheduler/control layer. Its identity,
 * reference and deadline remain fixed while it is polled; no device is accessed. */
typedef struct {
    uint8_t valid, waypoint_valid, heading_valid;
    uint64_t assessment_id, request_id, deadline_us, scene_reference;
    TargetSearchEpoch epoch;
    MidtermAction action;
    MidtermGeometry geometry;
    float waypoint_m[3], heading_deg, sector_half_span_deg;
    uint64_t yaw_reference, sector_grant_id;
} MidtermActionRequest;

/* Public modules echo the exact request identity. Completion facts remain
 * separate: e.g. navigation arrival does not imply landing or disarming. */
typedef struct {
    uint64_t assessment_id, request_id, timestamp_us, scene_reference;
    TargetSearchEpoch epoch;
    MidtermAction action;
    MidtermFeedbackStatus status;
    uint8_t position_reached, height_reached, stable_duration_met;
} MidtermActionFeedback;

/* Enriched by the common context provider, alongside SensorSnapshot.search.
 * Ready flags are public facts, not values synthesized by this strategy. */
typedef struct {
    uint64_t timestamp_us, start_id, start_us, scene_reference, resume_version;
    MidtermOrigin origin;
    uint8_t cancel, finish_requested, preflight_ready, scene_ready;
    /* Public provider confirms its candidate set/filter is restricted to this scene. */
    uint8_t candidate_set_ready;
    uint8_t pose_valid, heading_valid, stable, recovery_complete;
    uint8_t retry_allowed, power_allows_task, return_path_valid;
    uint8_t local_hold_valid, landing_area_valid, landed, disarmed, hangar_landed;
    MidtermActionFeedback feedback;
} MidtermPublicState;

typedef struct {
    uint64_t assessment_id, start_us, deadline_us, cleanup_deadline_us;
    uint64_t cancelled_action_id;
    MidtermPhase phase;
    MidtermReason reason;
    uint8_t scoring_closed, vision_unavailable, public_finish_required;
    uint8_t target_confirmed, ready_to_execute;
    MidtermActionRequest action;
} MidtermAssessmentReport;
#endif
