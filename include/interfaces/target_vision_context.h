#ifndef LUCKFOX_TARGET_VISION_CONTEXT_H
#define LUCKFOX_TARGET_VISION_CONTEXT_H
#include "target_search.h"
typedef struct {
    uint8_t valid, yaw_valid;
    uint64_t capture_us, yaw_reference;
    float capture_yaw_deg;
    TargetSearchEpoch epoch;
} TargetVisionFrameContext;
typedef struct {
    uint8_t ready, quality_ready;
    uint64_t capture_us;
    TargetSearchEpoch epoch;
    TargetAssociation relation;
    unsigned count;
    TargetCandidate candidates[TARGET_SEARCH_CANDIDATES_MAX];
} TargetAssociationEvidence;
typedef enum { TV_ADAPTER_OK, TV_ADAPTER_UNAVAILABLE, TV_ADAPTER_WAIT_ASSOCIATION,
               TV_ADAPTER_CONTEXT, TV_ADAPTER_QUALITY, TV_ADAPTER_ERROR } TargetVisionAdapterIssue;
#endif
