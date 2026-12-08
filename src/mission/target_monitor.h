#ifndef LUCKFOX_TARGET_MONITOR_H
#define LUCKFOX_TARGET_MONITOR_H
#include "target_search_common.h"
typedef struct {
    TargetSearchConfig config;
    TargetMonitorReport report;
    TargetSearchEpoch epoch;
    TargetVisionResult cached;
    uint64_t event_sequence, last_capture_us, last_now_us;
    uint64_t confirm_first_us, confirm_last_us;
    uint8_t initialized, have_epoch, interrupted;
} TargetMonitor;
/* Initialize a resident facts-only service; no flight permission is granted. */
int target_monitor_init(TargetMonitor *monitor, const TargetSearchConfig *config);
/* Tick at boot and during every task, including executor/COMMIT/safety ownership. */
int target_monitor_step(TargetMonitor *monitor, const SensorSnapshot *snapshot,
                         uint64_t now_us, TargetMonitorReport *report);
#endif
