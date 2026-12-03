#ifndef LUCKFOX_DOORFRAME_TRANSIT_H
#define LUCKFOX_DOORFRAME_TRANSIT_H

#include <stdint.h>

#include "doorframe_profile.h"

typedef enum {
    DOORFRAME_TRANSIT_WAIT_READY = 0,
    DOORFRAME_TRANSIT_ACCELERATE,
    DOORFRAME_TRANSIT_COMMIT,
    DOORFRAME_TRANSIT_COMPLETE,
    DOORFRAME_TRANSIT_ABORTED,
} DoorframeTransitState;

typedef struct {
    DoorframeProfile profile;
    float gate_normal_pitch_deg;
    float dynamic_pitch_deg;
    uint64_t max_runtime_us;
} DoorframeTransitConfig;

typedef struct {
    uint8_t ready_to_cross;
    uint8_t abort_requested;
    uint64_t now_us;
} DoorframeTransitInput;

typedef struct {
    DoorframeTransitState state;
    uint64_t elapsed_us;
    float desired_speed_mps;
    float desired_pitch_deg;
    uint8_t active;
    uint8_t committed;
    uint8_t complete;
    uint8_t aborted;
} DoorframeTransitOutput;

typedef struct {
    DoorframeTransitConfig config;
    DoorframeTransitState state;
    uint64_t started_us;
} DoorframeTransit;

int doorframe_transit_init(DoorframeTransit *transit,
                           const DoorframeTransitConfig *config);
int doorframe_transit_step(DoorframeTransit *transit,
                           const DoorframeTransitInput *input,
                           DoorframeTransitOutput *output);

#endif
