#ifndef LUCKFOX_TARGET_SEARCH_SERVICE_H
#define LUCKFOX_TARGET_SEARCH_SERVICE_H
#include "target_monitor.h"
#include "target_research.h"
#include "search_coordinator.h"
typedef struct {
    TargetMonitor monitor;
    SearchCoordinator coordinator;
    TargetResearch research;
} TargetSearchService;
/* Construct host-testable search components; does not choose the runtime task. */
int target_search_service_init(TargetSearchService *service, const TargetSearchConfig *config,
                                target_candidate_filter_fn filter, void *filter_context);
/* Resident observer hook: call after shared context publication on every tick,
 * irrespective of which task currently owns execution/control. */
int target_search_service_observe(void *context, SensorSnapshot *snapshot, uint64_t now_us);
#endif
