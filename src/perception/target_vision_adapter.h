#ifndef LUCKFOX_TARGET_VISION_ADAPTER_H
#define LUCKFOX_TARGET_VISION_ADAPTER_H
#include "flight_interfaces.h"
typedef int (*target_association_read_fn)(void *, const SensorSnapshot *, TargetAssociationEvidence *);
typedef struct {
    uint64_t max_age_us;
    target_association_read_fn read;
    void *context;
} TargetVisionAdapter;
/* Association and calibrated policy quality are injected, never synthesised. */
int target_vision_adapter_init(TargetVisionAdapter *, uint64_t, target_association_read_fn, void *);
int target_vision_adapter_update(void *, SensorSnapshot *, uint64_t);
#endif
