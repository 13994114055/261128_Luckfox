#ifndef LUCKFOX_TARGET_SEARCH_H
#define LUCKFOX_TARGET_SEARCH_H

#include <stdint.h>

#define TARGET_SEARCH_CANDIDATES_MAX 8u
#define TARGET_SEARCH_FLIGHT_BUDGET_US 150000000ULL
#define TARGET_SEARCH_SECTOR_BINS 181u

typedef struct { uint64_t flight, mission, target; } TargetSearchEpoch;
typedef enum { TS_OWNER_NONE, TS_OWNER_HOLD, TS_OWNER_NAVIGATION,
               TS_OWNER_EXECUTOR, TS_OWNER_SEARCH, TS_OWNER_SAFETY } TargetSearchOwner;
typedef enum { TS_PHASE_UNKNOWN, TS_PHASE_DEPARTURE, TS_PHASE_SEARCH,
               TS_PHASE_PREPARE, TS_PHASE_EXECUTE, TS_PHASE_COMMIT,
               TS_PHASE_RECOVERY } TargetSearchPhase;
typedef enum { TS_PURPOSE_NONE, TS_PURPOSE_A, TS_PURPOSE_B,
               TS_PURPOSE_C } TargetSearchPurpose;
typedef enum { TS_POLICY_PENDING, TS_POLICY_DENY, TS_POLICY_ALLOW } TargetSearchPolicy;
typedef enum { TS_VISION_NONE, TS_VISION_PENDING, TS_VISION_READY,
               TS_VISION_ERROR } TargetVisionProcessing;
typedef enum { TS_VISION_SOURCE_UNSPECIFIED, TS_VISION_SOURCE_LIVE,
               TS_VISION_SOURCE_TEST, TS_VISION_SOURCE_REPLAY } TargetVisionSource;

/* Optional bounded scan grant. Angles use the same right-positive yaw frame as
 * shared flight feedback. The provider freezes center/bounds for each grant. */
typedef struct {
    uint8_t enabled, valid, purpose_c;
    uint64_t grant_id, yaw_reference, deadline_us;
    float center_deg, left_deg, right_deg;
    float boundary_margin_deg;
} TargetSearchSector;
typedef enum { TS_MATCH_NONE, TS_MATCH_ORIGINAL, TS_MATCH_OTHER,
               TS_MATCH_UNCERTAIN } TargetAssociation;
typedef enum { TS_REPLY_NONE, TS_REPLY_ACCEPT, TS_REPLY_REJECT } TargetHandoffReply;

/* Instance identity and confidence are supplied by the vision/association
 * provider. quality_revision changes only when failure-relevant evidence improves. */
typedef struct {
    uint64_t id;
    uint64_t quality_revision;
    float confidence;
    uint8_t identity_trusted;
    uint8_t heading_valid;
    float heading_deg;
    uint64_t yaw_reference;
    int target_type;
} TargetCandidate;

typedef struct {
    TargetSearchEpoch epoch;
    TargetVisionProcessing processing;
    uint64_t capture_us;
    TargetAssociation original_relation;
    unsigned count;
    TargetCandidate candidates[TARGET_SEARCH_CANDIDATES_MAX];
    TargetVisionSource source;
    uint8_t capture_yaw_valid;
    float capture_yaw_deg;
    uint64_t yaw_reference;
} TargetVisionResult;

/* Written by the public scheduler/safety layer, not by target detection.
 * handoff_motion_ready asserts confirmed start position/direction, near-zero
 * speed, stable attitude and healthy sensors; target confirmation is separate. */
typedef struct {
    TargetSearchEpoch epoch;
    TargetSearchEpoch navigation_epoch;
    uint64_t timestamp_us, takeoff_us, original_id, navigation_request_id;
    uint64_t permit_version, actual_request_id, actual_lease_version;
    uint64_t hold_lease_version, yaw_reference;
    TargetSearchOwner owner, return_owner;
    TargetSearchPhase phase;
    uint8_t airborne, departure_complete, monitor_enabled;
    uint8_t search_allowed, healthy, hold_ready, handoff_motion_ready;
    uint8_t allow_early_c, interruptible;
    TargetSearchPolicy reselect_policy;
    /* Public execution result and release may arrive on different ticks. */
    uint64_t execution_id, result_execution_id, returned_execution_id;
    TargetSearchEpoch execution_epoch;
    uint8_t executed_target_complete;
    uint64_t reply_request_id, reply_proposal_id;
    TargetHandoffReply reply;
    TargetSearchEpoch reply_epoch;
    /* Zero preserves the original full-lap API. Managed admission and an outer
     * deadline let a mode constrain search without asserting actual ownership. */
    uint8_t session_managed, session_enabled, require_live_vision;
    uint8_t departure_optional;
    uint64_t outer_deadline_us;
    TargetSearchSector sector;
    /* The execution provider echoes the committed handoff it actually started. */
    uint64_t execution_request_id, execution_proposal_id;
} TargetSearchContext;

typedef struct {
    uint64_t flight_budget_us, context_age_us, camera_age_us, vision_age_us;
    uint64_t flight_state_age_us, max_evidence_gap_us;
    uint64_t loss_span_us, reconfirm_span_us, memory_us;
    uint64_t request_us, admission_us, pause_us, short_window_us;
    uint64_t local_us, scan_us, candidate_us, candidate_recheck_us;
    uint64_t motion_wait_us, handoff_us, transition_wait_us, max_tick_us;
    unsigned loss_samples, confirm_samples;
    float min_confidence, scan_rate_rad_s, local_rate_rad_s;
    float yaw_accel_rad_s2, local_half_span_deg, ready_yaw_rate_rad_s;
} TargetSearchConfig;

typedef enum { TS_OBS_UNAVAILABLE, TS_OBS_NO_TARGET, TS_OBS_VISIBLE,
               TS_OBS_SHORT_MISSING, TS_OBS_UNCERTAIN, TS_OBS_LOST,
               TS_OBS_RECONFIRMING } TargetObservationStatus;
typedef struct {
    TargetSearchEpoch epoch;
    TargetObservationStatus status;
    TargetVisionResult vision;
    uint8_t vision_available, new_result, loss_latched, demand_active, memory_valid;
    uint64_t loss_event_id, demand_id, restored_event_id, restored_loss_id;
    uint64_t missing_first_us, missing_last_us, last_seen_us;
    unsigned missing_count, reconfirm_count;
    TargetAssociation demand_reason;
    TargetCandidate memory;
} TargetMonitorReport;

typedef struct {
    TargetSearchEpoch epoch;
    uint64_t request_id, lease_version, transition_id, permit_version;
    uint64_t created_us, deadline_us, global_deadline_us, original_id, excluded_id;
    uint64_t short_deadline_us;
    TargetSearchPurpose purpose;
    TargetSearchOwner return_owner;
    uint8_t valid;
    TargetSearchSector sector;
} TargetSearchAuthorization;

typedef enum { TS_HANDOFF_NONE, TS_HANDOFF_PENDING, TS_HANDOFF_COMMITTED,
               TS_HANDOFF_WITHDRAWN, TS_HANDOFF_REJECTED,
               TS_HANDOFF_TIMEOUT } TargetHandoffState;
typedef struct {
    uint64_t request_id, proposal_id, candidate_id, deadline_us;
    TargetSearchEpoch epoch;
    TargetHandoffState state;
    TargetSearchOwner owner;
    uint8_t wait_motion;
} TargetHandoffDecision;

typedef enum { TS_REQUEST_NONE, TS_REQUEST_ACTIVE, TS_REQUEST_PAUSED,
               TS_REQUEST_SUCCEEDED, TS_REQUEST_CANCELLED,
               TS_REQUEST_EXHAUSTED, TS_REQUEST_EXPIRED,
               TS_REQUEST_DENIED } TargetSearchRequestState;

typedef enum { TS_FAILURE_NONE, TS_FAILURE_MOTION_TIMEOUT,
               TS_FAILURE_REQUEST_TIMEOUT, TS_FAILURE_PAUSE_TIMEOUT,
               TS_FAILURE_FLIGHT_TIMEOUT } TargetSearchFailure;
typedef struct {
    TargetSearchAuthorization authorization;
    TargetSearchRequestState state;
    TargetSearchFailure failure_reason;
    TargetHandoffDecision handoff;
    uint64_t restored_event_id;
    uint8_t request_release, establish_hold;
} TargetSearchCoordination;

/* Requests are consumed by public control/safety arbitration. No neutral RC or
 * thrust is invented when the request is absent or its permission is revoked. */
typedef struct {
    uint8_t valid, rebuild_reference;
    TargetSearchEpoch epoch;
    uint64_t request_id, lease_version;
    float yaw_rate_rad_s;
    TargetSearchSector sector;
} TargetSearchMotion;

typedef enum { TS_RESEARCH_IDLE, TS_RESEARCH_WAIT_READY, TS_RESEARCH_SHORT_WAIT,
               TS_RESEARCH_LOCAL, TS_RESEARCH_SCAN, TS_RESEARCH_CONFIRM,
               TS_RESEARCH_RECHECK, TS_RESEARCH_MOTION_WAIT,
               TS_RESEARCH_HANDOFF, TS_RESEARCH_WAIT_TRANSITION,
               TS_RESEARCH_PAUSED, TS_RESEARCH_SUCCESS,
               TS_RESEARCH_EXHAUSTED, TS_RESEARCH_EXPIRED,
               TS_RESEARCH_ABORTED } TargetResearchState;
typedef struct {
    TargetSearchEpoch epoch;
    uint64_t request_id, transition_id;
    TargetSearchPurpose purpose;
    TargetResearchState state;
    TargetSearchFailure failure_reason;
    TargetSearchMotion motion;
    TargetCandidate candidate;
    uint8_t target_confirmed, ready_to_execute;
    uint8_t conversion_requested, expansion_requested, withdraw_proposal;
    uint64_t proposal_id, proposal_deadline_us, proposal_lease_version;
    /* Fixed validity limits published before public handoff arbitration. */
    uint64_t candidate_deadline_us, motion_deadline_us;
    float covered_deg;
    /* Sector coverage is a bounded set of fresh source-image heading bins,
     * independent of the aircraft's travelled/oscillated angular distance. */
    uint64_t coverage_grant_id;
    float covered_left_deg, covered_right_deg;
    uint8_t coverage_bins[TARGET_SEARCH_SECTOR_BINS];
} TargetResearchReport;

#endif
