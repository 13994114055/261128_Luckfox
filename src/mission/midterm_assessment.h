#ifndef LUCKFOX_MIDTERM_ASSESSMENT_H
#define LUCKFOX_MIDTERM_ASSESSMENT_H
#include "target_search_service.h"

typedef struct {
    MidtermScene scene;
    uint8_t hangar_enabled;
    float return_height_m, initial_half_span_deg, expanded_half_span_deg;
    uint64_t feedback_age_us, cleanup_reserve_us, cleanup_budget_us;
    uint64_t preflight_us, takeoff_us, departure_us, prepare_us, align_us;
    uint64_t execution_us, recovery_us, release_us, return_us, landing_us;
} MidtermAssessmentConfig;

typedef struct {
    MidtermAssessmentConfig config;
    MidtermGeometry geometry;
    MidtermAssessmentReport report;
    TargetSearchService search;
    MidtermPhase phase, resume_phase;
    uint64_t last_now_us, phase_deadline_us, action_sequence, scene_reference;
    uint64_t blocked_resume_version, execution_id, finished_execution_id;
    uint64_t execution_request_id, execution_proposal_id;
    uint64_t resume_deadline_us;
    uint64_t resume_version_seen, alignment_permit_version;
    TargetSearchEpoch execution_epoch;
    TargetSearchSector alignment_sector;
    MidtermAction landing_action;
    uint8_t initialized, search_session, execution_result, execution_returned;
    uint8_t execution_complete, phase_entered, alignment_bound, cleanup_waiting_resume;
} MidtermAssessment;

/* Populate draft host-development defaults; return height remains explicit.
 * These budgets and sector parameters require platform/flight validation. */
int midterm_assessment_config_default(MidtermAssessmentConfig *config,
                                      MidtermScene scene, float return_height_m);
/* Build a single-aircraft strategy with external vision, navigation and safety.
 * The optional allowed-set filter is passed to the existing target selector. */
int midterm_assessment_init(MidtermAssessment *assessment,
                            const MidtermAssessmentConfig *config,
                            const TargetSearchConfig *search_config,
                            target_candidate_filter_fn filter, void *filter_context);
/* Runtime resident hook: restrict current permissions/deadlines before search
 * coordination; observe targets even during navigation/execution/recovery. */
int midterm_assessment_observe(void *context, SensorSnapshot *snapshot, uint64_t now_us);
/* Existing MissionTask adapter publishes only requests and search hold/yaw. */
MissionTask midterm_assessment_mission_task(MidtermAssessment *assessment);
#endif
