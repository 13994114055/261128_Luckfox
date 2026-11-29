#include "target_research.h"

#include <math.h>

#define SECTOR_COUNT 15
#define SECTOR_DEG (360.0f / SECTOR_COUNT)
#define SETTLED_ERROR_DEG 4.0f
#define HOLD_READY_MS 250
#define SECTOR_DWELL_MS 350
#define SECTOR_TIMEOUT_MS 4000
#define CANDIDATE_CHANGE_DEG 8.0f

float target_research_angle_difference(float a, float b)
{
    return remainderf(a - b, 360.0f);
}

void target_research_track(TargetResearch *state, float bearing_deg)
{
    const int locked = state->locked || state->active;
    *state = (TargetResearch){.have_previous=1, .locked=locked,
                              .previous_bearing_deg=bearing_deg};
}

void target_research_begin(TargetResearch *state, float yaw_deg)
{
    state->active = 1;
    state->start_yaw_deg = state->heading_deg = yaw_deg;
}

int target_research_observe(TargetResearch *state, float bearing_deg)
{
    if (!state->have_candidate ||
        fabsf(target_research_angle_difference(bearing_deg, state->candidate_bearing_deg)) >
            CANDIDATE_CHANGE_DEG) {
        state->have_candidate = 1;
        state->candidate_bearing_deg = bearing_deg;
        return 1;
    }
    return 0;
}

float target_research_step(TargetResearch *state, uint64_t now_ms, int hold_ready,
                           float yaw_deg, float yaw_rate_rad_s)
{
    if (state->done) return state->heading_deg;
    if (!hold_ready) {
        state->ready_since_ms = state->sector_since_ms = state->settled_since_ms = 0;
        if (!state->paused) state->heading_deg = yaw_deg;
        state->paused = 1;
        return state->heading_deg;
    }
    if (!state->ready_since_ms) state->ready_since_ms = now_ms;
    if (now_ms - state->ready_since_ms < HOLD_READY_MS) return state->heading_deg;
    state->paused = 0;

    if (!state->sector_since_ms) state->sector_since_ms = now_ms;
    state->heading_deg = target_research_angle_difference(
        state->start_yaw_deg + state->sector * SECTOR_DEG, 0.0f);
    if (now_ms - state->sector_since_ms >= SECTOR_TIMEOUT_MS) {
        state->heading_deg = yaw_deg;
        state->done = 1;
    } else if (fabsf(target_research_angle_difference(state->heading_deg, yaw_deg)) >
                   SETTLED_ERROR_DEG ||
               fabsf(yaw_rate_rad_s) > TARGET_RESEARCH_YAW_SETTLED_RAD_S) {
        state->settled_since_ms = 0;
    } else {
        if (!state->settled_since_ms) state->settled_since_ms = now_ms;
        if (now_ms - state->settled_since_ms >= SECTOR_DWELL_MS) {
            if (state->sector + 1 == SECTOR_COUNT) {
                state->done = 1;
            } else {
                ++state->sector;
                state->sector_since_ms = state->settled_since_ms = 0;
            }
        }
    }
    return state->heading_deg;
}
