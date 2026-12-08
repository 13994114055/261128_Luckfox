#ifndef LUCKFOX_TARGET_SEARCH_COMMON_H
#define LUCKFOX_TARGET_SEARCH_COMMON_H
#include "flight_interfaces.h"

/* Shared pure validation helpers; they own no device or scheduling state. */
int ts_epoch_equal(TargetSearchEpoch a, TargetSearchEpoch b);
int ts_epoch_older(TargetSearchEpoch a, TargetSearchEpoch b);
int ts_fresh(uint64_t stamp, uint64_t now, uint64_t limit);
uint64_t ts_deadline(uint64_t now, uint64_t budget, uint64_t cap);
int ts_config_valid(const TargetSearchConfig *config);
const TargetCandidate *ts_find(const TargetMonitorReport *report, uint64_t id,
                                float min_confidence);
int ts_candidate_trusted(const TargetCandidate *candidate, float confidence);
int ts_flight_ready(const SensorSnapshot *snapshot, const TargetSearchConfig *c,
                     uint64_t now);
int ts_motion_ready(const SensorSnapshot *snapshot, const TargetSearchConfig *c,
                     uint64_t now);
float ts_wrap_deg(float value);
int ts_sector_valid(const TargetSearchSector *sector, uint64_t yaw_reference,
                      uint64_t now_us);
int ts_sector_contains(const TargetSearchSector *sector, float yaw_deg);
#endif
