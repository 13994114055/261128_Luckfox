#ifndef LUCKFOX_TARGET_RESEARCH_H
#define LUCKFOX_TARGET_RESEARCH_H
#include "target_search_common.h"
#include "mission_task.h"

/* Optional target-set policy. NULL leaves the supplied candidate set unchanged;
 * identity/quality and original-target constraints are always enforced. */
typedef int (*target_candidate_filter_fn)(void *context, const TargetCandidate *candidate,
                                         const TargetSearchContext *mission);
typedef struct {
    TargetSearchConfig config;
    TargetResearchReport report;
    TargetSearchAuthorization authorization;
    target_candidate_filter_fn filter;
    void *filter_context;
    TargetResearchState state, source_state, resume_state;
    uint64_t last_now_us, lease_version, transition_id, yaw_reference;
    uint64_t admission_deadline_us, local_deadline_us, scan_deadline_us;
    uint64_t candidate_deadline_us, recheck_deadline_us, motion_deadline_us;
    uint64_t transition_deadline_us, candidate_first_us, candidate_last_us;
    uint64_t consumed_frame_us, proposal_sequence;
    uint64_t restored_event_id;
    unsigned confirm_count;
    TargetCandidate candidate;
    uint64_t failed_id[TARGET_SEARCH_CANDIDATES_MAX];
    uint64_t failed_revision[TARGET_SEARCH_CANDIDATES_MAX];
    unsigned failed_cursor;
    float rate_rad_s, last_yaw_deg, unwrapped_deg, min_yaw_deg, max_yaw_deg;
    float local_center_deg;
    int local_direction;
    uint8_t initialized, yaw_initialized, confirmed, association_uncertain;
    uint8_t sector_left_reached, sector_right_reached;
    TargetSearchSector coverage_sector;
} TargetResearch;

/* Initialize explicit parameters and optional selection policy, without devices. */
int target_research_init(TargetResearch *research, const TargetSearchConfig *config,
                          target_candidate_filter_fn filter, void *filter_context);
/* Execute the authorized strategy, consuming only shared snapshot/derived facts. */
int target_research_step(TargetResearch *research, const SensorSnapshot *snapshot,
                          const TargetMonitorReport *monitor,
                          const TargetSearchCoordination *coordination, uint64_t now_us,
                          TargetResearchReport *report);
/* Existing task callback exposes resident strategy requests, never raw RC/MSP. */
MissionTask target_research_mission_task(TargetResearch *research);
#endif
