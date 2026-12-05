#ifndef LUCKFOX_SEARCH_COORDINATOR_H
#define LUCKFOX_SEARCH_COORDINATOR_H
#include "target_search_common.h"
#define TARGET_SEARCH_DECISIONS_MAX 8u
typedef struct {
    TargetSearchConfig config;
    TargetSearchCoordination output;
    TargetSearchEpoch epoch;
    uint64_t flight_id, takeoff_us, global_deadline_us, last_now_us;
    uint64_t request_sequence, lease_sequence, transition_sequence;
    uint64_t last_navigation_id, last_demand_id, last_restored_id;
    uint64_t blocked_permit, admission_deadline_us, pause_deadline_us;
    uint64_t execution_id, finished_execution_id;
    uint8_t execution_result, execution_returned, execution_completed;
    uint8_t initialized, clock_fault;
    TargetHandoffDecision decisions[TARGET_SEARCH_DECISIONS_MAX];
    unsigned decision_cursor;
} SearchCoordinator;
/* Initialize search-only coordination; public health and recovery stay external. */
int search_coordinator_init(SearchCoordinator *coordinator, const TargetSearchConfig *config);
/* Advance the one active request using current facts and previous search output. */
int search_coordinator_step(SearchCoordinator *coordinator, const SensorSnapshot *snapshot,
                            const TargetMonitorReport *monitor,
                            const TargetResearchReport *previous, uint64_t now_us,
                            TargetSearchCoordination *output);
/* Query bounded terminal handoff history without changing any control owner. */
int search_coordinator_decision(const SearchCoordinator *coordinator, uint64_t request_id,
                                uint64_t proposal_id, TargetHandoffDecision *decision);
#endif
