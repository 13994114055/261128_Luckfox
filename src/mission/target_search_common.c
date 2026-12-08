#include "target_search_common.h"
#include <math.h>
#include <stdint.h>

/* Compare all context versions, so a delayed result cannot cross task/target
 * replacement or a new flight even if its numeric request ID happens to match. */
int ts_epoch_equal(TargetSearchEpoch a, TargetSearchEpoch b)
{ return a.flight == b.flight && a.mission == b.mission && a.target == b.target; }

/* Public version counters increase lexicographically; target versions may start
 * again in a new mission, and all task counters may start again in a new flight. */
int ts_epoch_older(TargetSearchEpoch a, TargetSearchEpoch b)
{
    if (a.flight != b.flight) return a.flight < b.flight;
    if (a.mission != b.mission) return a.mission < b.mission;
    return a.target < b.target;
}

/* Every freshness check uses source time, never the time a callback was polled. */
int ts_fresh(uint64_t stamp, uint64_t now, uint64_t limit)
{ return stamp && stamp <= now && now - stamp <= limit; }

/* Saturate additions and cap each local deadline by the inherited outer limit. */
uint64_t ts_deadline(uint64_t now, uint64_t budget, uint64_t cap)
{
    uint64_t end = budget > UINT64_MAX - now ? UINT64_MAX : now + budget;
    return end < cap ? end : cap;
}

/* Parameters must be explicit and finite. These checks validate structure and
 * units, not an airframe's safe operating envelope or actual sensor tuning. */
int ts_config_valid(const TargetSearchConfig *c)
{
    return c && c->flight_budget_us && c->context_age_us && c->camera_age_us &&
        c->vision_age_us && c->flight_state_age_us && c->max_evidence_gap_us &&
        c->memory_us && c->request_us && c->admission_us && c->pause_us &&
        c->short_window_us && c->local_us && c->scan_us && c->candidate_us &&
        c->candidate_recheck_us && c->motion_wait_us && c->handoff_us &&
        c->transition_wait_us && c->max_tick_us && c->loss_samples >= 2 &&
        c->confirm_samples >= 2 && isfinite(c->min_confidence) &&
        c->min_confidence > 0.0f && c->min_confidence <= 1.0f &&
        isfinite(c->scan_rate_rad_s) && c->scan_rate_rad_s > 0.0f &&
        isfinite(c->local_rate_rad_s) && c->local_rate_rad_s > 0.0f &&
        isfinite(c->yaw_accel_rad_s2) && c->yaw_accel_rad_s2 > 0.0f &&
        isfinite(c->local_half_span_deg) && c->local_half_span_deg > 0.0f &&
        c->local_half_span_deg < 180.0f && isfinite(c->ready_yaw_rate_rad_s) &&
        c->ready_yaw_rate_rad_s >= 0.0f;
}

/* A class label or a fresh image alone is insufficient instance evidence. */
int ts_candidate_trusted(const TargetCandidate *v, float confidence)
{
    return v && v->id && v->identity_trusted && isfinite(v->confidence) &&
        v->confidence >= confidence && v->confidence <= 1.0f;
}

/* Retrieve only a currently usable candidate from the bounded cached result. */
const TargetCandidate *ts_find(const TargetMonitorReport *r, uint64_t id,
                                float confidence)
{
    if (!r->vision_available || r->vision.count > TARGET_SEARCH_CANDIDATES_MAX) return NULL;
    for (unsigned i = 0; i < r->vision.count; ++i)
        if (r->vision.candidates[i].id == id &&
            ts_candidate_trusted(&r->vision.candidates[i], confidence))
            return &r->vision.candidates[i];
    return NULL;
}

/* Search consumes fresh FC yaw/rate feedback; public health owns the remaining
 * sensor and stability policy. Invalid feedback never becomes a scan request. */
int ts_flight_ready(const SensorSnapshot *s, const TargetSearchConfig *c, uint64_t now)
{
    return s->flight.attitude_valid && s->flight.gyro_valid &&
        ts_fresh(s->flight.attitude_timestamp_us, now, c->flight_state_age_us) &&
        ts_fresh(s->flight.gyro_timestamp_us, now, c->flight_state_age_us) &&
        isfinite(s->flight.yaw_deg) && isfinite(s->flight.gyro_rad_s[2]);
}

/* The shared handoff predicate includes start position/direction and stable
 * near-zero motion. Check measured yaw independently of that aggregate flag. */
int ts_motion_ready(const SensorSnapshot *s, const TargetSearchConfig *c, uint64_t now)
{
    return s->search.handoff_motion_ready && s->search.healthy &&
        ts_flight_ready(s, c, now) &&
        fabsf(s->flight.gyro_rad_s[2]) <= c->ready_yaw_rate_rad_s;
}

/* Unwrap individual yaw increments across the FC's +/-180 or 0..360 boundary. */
float ts_wrap_deg(float v)
{
    v = fmodf(v + 180.0f, 360.0f);
    if (v < 0.0f) v += 360.0f;
    return v - 180.0f;
}

/* Reject malformed or expired optional grants before search or handoff. A full
 * lap remains available only to callers which do not enable sector mode. */
int ts_sector_valid(const TargetSearchSector *g, uint64_t reference, uint64_t now)
{
    return !g->enabled || (g->valid && g->grant_id && g->yaw_reference == reference &&
        now < g->deadline_us && isfinite(g->center_deg) && isfinite(g->left_deg) &&
        isfinite(g->right_deg) && g->left_deg < g->right_deg &&
        g->left_deg >= -90.0f && g->right_deg <= 90.0f &&
        isfinite(g->boundary_margin_deg) && g->boundary_margin_deg > 0.0f &&
        2.0f * g->boundary_margin_deg < g->right_deg - g->left_deg);
}

/* Actual feedback outside an authorized sector needs public intervention, not
 * another ordinary scan request which would start beyond the granted bounds. */
int ts_sector_contains(const TargetSearchSector *g, float yaw)
{
    if (!g->enabled) return 1;
    float e = ts_wrap_deg(yaw - g->center_deg);
    return isfinite(e) && e >= g->left_deg && e <= g->right_deg;
}
