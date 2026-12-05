#include "target_search_service.h"
#include <string.h>

/* All components use one explicit parameter set and source clock. No camera,
 * serial, threads, YOLO model or separate safety supervisor is created. */
int target_search_service_init(TargetSearchService *s, const TargetSearchConfig *config,
                                target_candidate_filter_fn filter, void *context)
{
    if (!s || !ts_config_valid(config)) return -1;
    TargetSearchConfig copy = *config;
    memset(s, 0, sizeof(*s));
    return target_monitor_init(&s->monitor, &copy) ||
        search_coordinator_init(&s->coordinator, &copy) ||
        target_research_init(&s->research, &copy, filter, context) ? -1 : 0;
}

/* Monitor always runs first. Coordinator consumes current facts and the prior
 * strategy event; new search output is consumed on the next tick. Handoff checks
 * use current facts, so a same-tick target invalidation beats a late acceptance. */
int target_search_service_observe(void *context, SensorSnapshot *snapshot, uint64_t now)
{
    TargetSearchService *s = context;
    if (!s || !snapshot) return -1;
    TargetResearchReport report;
    if (target_monitor_step(&s->monitor, snapshot, now, &snapshot->target_observation) != 0)
        return -1;
    if (search_coordinator_step(&s->coordinator, snapshot, &snapshot->target_observation,
        &s->research.report, now, &snapshot->search_coordination) != 0) return -1;
    return target_research_step(&s->research, snapshot, &snapshot->target_observation,
                                &snapshot->search_coordination, now, &report);
}
