#ifndef DRONE_TARGET_RESEARCH_H
#define DRONE_TARGET_RESEARCH_H

#include <stdint.h>

#define TARGET_RESEARCH_EXCLUSION_DEG 12.0f
#define TARGET_RESEARCH_YAW_SETTLED_RAD_S 0.12f

typedef struct {
    int have_previous, active, done, paused, have_candidate, locked;
    unsigned sector;
    float previous_bearing_deg, candidate_bearing_deg;
    float start_yaw_deg, heading_deg;
    uint64_t ready_since_ms, sector_since_ms, settled_since_ms;
} TargetResearch;

float target_research_angle_difference(float a, float b);
void target_research_track(TargetResearch *state, float bearing_deg);
void target_research_begin(TargetResearch *state, float yaw_deg);
/* Returns whether the selected observation starts a different candidate streak. */
int target_research_observe(TargetResearch *state, float bearing_deg);
/* Heading setpoint in the same frame as MSP yaw. Hold controls the other axes. */
float target_research_step(TargetResearch *state, uint64_t now_ms, int hold_ready,
                           float yaw_deg, float yaw_rate_rad_s);

#endif
