#include "target_research.h"
#include <math.h>
#include <string.h>

/* Initialize an inert strategy. The candidate filter is the reserved target-set
 * boundary; actual association, YOLO and safety/recovery are external. */
int target_research_init(TargetResearch *r, const TargetSearchConfig *config,
                          target_candidate_filter_fn filter, void *context)
{
    if (!r || !ts_config_valid(config)) return -1;
    TargetSearchConfig copy = *config;
    memset(r, 0, sizeof(*r));
    r->config = copy;
    r->filter = filter;
    r->filter_context = context;
    r->initialized = 1;
    return 0;
}

/* Fetch a candidate even if its association/quality is currently insufficient;
 * such a selected instance gets a bounded validation interval, not confirmation. */
static const TargetCandidate *present(const TargetMonitorReport *m, uint64_t id)
{
    if (!m->vision_available || !id) return NULL;
    for (unsigned i = 0; i < m->vision.count && i < TARGET_SEARCH_CANDIDATES_MAX; ++i)
        if (m->vision.candidates[i].id == id) return &m->vision.candidates[i];
    return NULL;
}

/* Suppress unchanged failed candidates until the provider supplies meaningful
 * improved evidence. A different capture timestamp alone cannot bypass this. */
static int eligible(const TargetResearch *r, const SensorSnapshot *s, const TargetCandidate *v)
{
    if (!v->id || v->id == r->authorization.excluded_id ||
        !isfinite(v->confidence) || v->confidence < 0.0f || v->confidence > 1.0f ||
        (r->authorization.purpose == TS_PURPOSE_B && v->id != r->authorization.original_id) ||
        (r->filter && !r->filter(r->filter_context, v, &s->search))) return 0;
    for (unsigned i = 0; i < TARGET_SEARCH_CANDIDATES_MAX; ++i)
        if (r->failed_id[i] == v->id && v->quality_revision <= r->failed_revision[i]) return 0;
    return 1;
}

/* Select one instance and keep it fixed throughout validation. Prefer trusted
 * evidence; different instances never contribute to one confirmation fragment. */
static const TargetCandidate *select_candidate(TargetResearch *r, const SensorSnapshot *s,
                                                const TargetMonitorReport *m)
{
    const TargetCandidate *best = NULL;
    for (unsigned i = 0; i < m->vision.count && i < TARGET_SEARCH_CANDIDATES_MAX; ++i) {
        const TargetCandidate *v = &m->vision.candidates[i];
        if (eligible(r, s, v) && (!best || v->identity_trusted > best->identity_trusted ||
            (v->identity_trusted == best->identity_trusted && v->confidence > best->confidence)))
            best = v;
    }
    return best;
}

/* Reset only the capture/reference-dependent sweep after a regrant. Absolute
 * budgets and current A/B/C purpose survive; local oscillation is not a full lap. */
static void reset_reference(TargetResearch *r, const SensorSnapshot *s)
{
    const TargetSearchSector *g = &r->authorization.sector;
    if (g->enabled && g->grant_id != r->report.coverage_grant_id) {
        if (!r->coverage_sector.enabled || g->yaw_reference != r->coverage_sector.yaw_reference ||
            g->center_deg != r->coverage_sector.center_deg) {
            memset(r->report.coverage_bins, 0, sizeof(r->report.coverage_bins));
            r->report.covered_deg = 0.0f;
        }
        r->coverage_sector = *g;
        r->report.coverage_grant_id = g->grant_id;
        r->sector_left_reached = r->sector_right_reached = 0;
        float e = ts_wrap_deg(s->flight.yaw_deg - g->center_deg);
        if (e <= g->left_deg + g->boundary_margin_deg) r->sector_left_reached = 1;
    }
    r->yaw_initialized = 1;
    r->last_yaw_deg = s->flight.yaw_deg;
    r->unwrapped_deg = r->min_yaw_deg = r->max_yaw_deg = 0.0f;
    r->yaw_reference = s->search.yaw_reference;
    r->local_center_deg = s->flight.yaw_deg;
    r->local_direction = 1;
    r->rate_rad_s = 0.0f;
}

/* Enter an internal search phase once. Previously established phase deadlines
 * are reused after candidate failures and after authorization renewal. */
static void begin_search(TargetResearch *r, const TargetMonitorReport *m, uint64_t now)
{
    if (r->authorization.purpose == TS_PURPOSE_B) {
        if (now < r->authorization.short_deadline_us) r->state = TS_RESEARCH_SHORT_WAIT;
        else {
            if (!r->local_deadline_us)
                r->local_deadline_us = ts_deadline(now, r->config.local_us, r->authorization.deadline_us);
            r->state = TS_RESEARCH_LOCAL;
            if (m->memory_valid && m->memory.heading_valid &&
                m->memory.yaw_reference == r->yaw_reference && isfinite(m->memory.heading_deg))
                r->local_center_deg = m->memory.heading_deg;
        }
    } else {
        if (!r->scan_deadline_us)
            r->scan_deadline_us = ts_deadline(now, r->config.scan_us, r->authorization.deadline_us);
        r->state = TS_RESEARCH_SCAN;
    }
}

/* A candidate consumes the remaining source-phase budget while validation and
 * deceleration run together. Source counters/deadline are never recreated. */
static void begin_candidate(TargetResearch *r, const TargetCandidate *v, uint64_t now)
{
    r->source_state = r->state;
    uint64_t cap = r->state == TS_RESEARCH_LOCAL ? r->local_deadline_us :
        r->state == TS_RESEARCH_SCAN ? r->scan_deadline_us : r->authorization.deadline_us;
    if (!cap) cap = r->authorization.deadline_us;
    r->candidate_deadline_us = ts_deadline(now, r->config.candidate_us, cap);
    r->candidate = *v;
    r->association_uncertain = !v->identity_trusted;
    r->candidate_first_us = r->candidate_last_us = 0;
    r->confirm_count = 0;
    r->confirmed = 0;
    r->state = TS_RESEARCH_CONFIRM;
}

/* Return from a nonvisual handoff result without labelling the target visually
 * invalid. Request and source-phase deadlines remain exactly as established. */
static void return_to_source(TargetResearch *r)
{
    r->confirmed = 0;
    r->confirm_count = 0;
    r->candidate_first_us = r->candidate_last_us = 0;
    r->report.proposal_id = r->report.proposal_deadline_us = 0;
    r->state = r->source_state;
    memset(&r->candidate, 0, sizeof(r->candidate));
}

/* Retain a bounded visual-validation failure, then return to the original phase.
 * Receiver readiness and motion timeouts must not enter this evidence cache. */
static void fail_candidate(TargetResearch *r)
{
    unsigned index = TARGET_SEARCH_CANDIDATES_MAX;
    for (unsigned i = 0; i < TARGET_SEARCH_CANDIDATES_MAX; ++i)
        if (r->failed_id[i] == r->candidate.id) { index = i; break; }
    if (index == TARGET_SEARCH_CANDIDATES_MAX) {
        if (r->failed_cursor == TARGET_SEARCH_CANDIDATES_MAX) {
            r->state = TS_RESEARCH_EXHAUSTED;
            r->confirmed = 0;
            return;
        }
        index = r->failed_cursor++;
    }
    r->failed_id[index] = r->candidate.id;
    r->failed_revision[index] = r->candidate.quality_revision;
    return_to_source(r);
    if (r->association_uncertain && r->authorization.purpose != TS_PURPOSE_C) {
        r->transition_deadline_us = ts_deadline(r->last_now_us, r->config.transition_wait_us,
                                                r->authorization.deadline_us);
        r->state = TS_RESEARCH_WAIT_TRANSITION;
        r->report.conversion_requested = 1;
    }
}

/* Motion failure ends this request as specified by the strategy. A still-trusted
 * observation remains reusable by an explicit retry; it never enters the visual
 * failed-instance cache or silently obtains another motion waiting window. */
static void motion_timeout(TargetResearch *r)
{
    r->state = TS_RESEARCH_EXHAUSTED;
    r->report.failure_reason = TS_FAILURE_MOTION_TIMEOUT;
    r->report.ready_to_execute = 0;
    r->report.withdraw_proposal = r->report.proposal_id != 0;
    r->confirmed = 0;
}

/* Visual evidence is checked against current purpose/identity, separate from
 * motion readiness. A valid monitor restoration can reuse its confirmation. */
static void validate_candidate(TargetResearch *r, const TargetMonitorReport *m, uint64_t now)
{
    const TargetCandidate *v = present(m, r->candidate.id);
    if (now >= r->candidate_deadline_us) { fail_candidate(r); return; }
    if (!m->new_result || m->vision.capture_us <= r->consumed_frame_us) return;
    r->consumed_frame_us = m->vision.capture_us;
    int trusted = ts_candidate_trusted(v, r->config.min_confidence) &&
        (v->id != r->authorization.original_id || m->vision.original_relation == TS_MATCH_ORIGINAL);
    if (v) {
        r->candidate = *v;
        r->association_uncertain = !v->identity_trusted ||
            (v->id == r->authorization.original_id && m->vision.original_relation != TS_MATCH_ORIGINAL);
    }
    if (trusted) {
        if (!r->confirm_count || m->vision.capture_us - r->candidate_last_us > r->config.max_evidence_gap_us) {
            r->confirm_count = 0;
            r->candidate_first_us = m->vision.capture_us;
        }
        r->candidate = *v;
        r->candidate_last_us = m->vision.capture_us;
        ++r->confirm_count;
        r->state = TS_RESEARCH_CONFIRM;
        if ((r->confirm_count >= r->config.confirm_samples &&
             r->candidate_last_us - r->candidate_first_us >= r->config.reconfirm_span_us) ||
            (r->candidate.id == r->authorization.original_id && !m->loss_latched &&
             m->status == TS_OBS_VISIBLE && m->restored_event_id)) {
            r->confirmed = 1;
            r->motion_deadline_us = ts_deadline(now, r->config.motion_wait_us, r->candidate_deadline_us);
            r->state = TS_RESEARCH_MOTION_WAIT;
        }
    } else {
        r->confirm_count = 0;
        r->candidate_first_us = r->candidate_last_us = 0;
        if (!v && r->state != TS_RESEARCH_RECHECK) {
            r->recheck_deadline_us = ts_deadline(now, r->config.candidate_recheck_us, r->candidate_deadline_us);
            r->state = TS_RESEARCH_RECHECK;
        }
        if (v) r->state = TS_RESEARCH_CONFIRM;
    }
}

/* B may request C, but only coordinator approval changes its purpose. Expansion
 * is a reserved result interface; no translation/height change is implemented. */
static void range_exhausted(TargetResearch *r, uint64_t now)
{
    r->report.expansion_requested = 1;
    if (r->authorization.purpose == TS_PURPOSE_B ||
        (r->authorization.sector.enabled && r->authorization.purpose == TS_PURPOSE_A)) {
        r->transition_deadline_us = ts_deadline(now, r->config.transition_wait_us,
                                                r->authorization.deadline_us);
        r->state = TS_RESEARCH_WAIT_TRANSITION;
    } else {
        r->report.expansion_requested = 1;
        r->state = TS_RESEARCH_EXHAUSTED;
    }
}

/* Consume source-image yaw once. One-degree bins represent sampled headings,
 * not inferred coverage of unseen gaps or the camera's uncalibrated field of view. */
static void record_sector_coverage(TargetResearch *r, const TargetMonitorReport *m)
{
    const TargetSearchSector *g = &r->authorization.sector;
    if (!g->enabled || !m->new_result || !m->vision.capture_yaw_valid ||
        m->vision.yaw_reference != g->yaw_reference ||
        !isfinite(m->vision.capture_yaw_deg)) return;
    float e = ts_wrap_deg(m->vision.capture_yaw_deg - g->center_deg);
    if (e < g->left_deg || e > g->right_deg) return;
    int bin = (int)floorf(e + 90.0f);
    if (bin < 0 || bin >= (int)TARGET_SEARCH_SECTOR_BINS) return;
    r->report.coverage_bins[bin] = 1;
    unsigned count = 0;
    int first = -1, last = -1;
    for (unsigned i = 0; i < TARGET_SEARCH_SECTOR_BINS; ++i) {
        if (!r->report.coverage_bins[i]) continue;
        if (first < 0) first = (int)i;
        last = (int)i;
        ++count;
    }
    r->report.covered_deg = fminf((float)count, g->right_deg - g->left_deg);
    r->report.covered_left_deg = (float)first - 90.0f;
    r->report.covered_right_deg = (float)last - 90.0f;
}

/* Build a slew-limited yaw request on public XY/height hold. No motor command,
 * thrust estimate, camera access or duplicate controller is created here. */
static void request_motion(TargetResearch *r, const SensorSnapshot *s, uint64_t elapsed)
{
    float desired = 0.0f;
    if (r->state == TS_RESEARCH_SCAN) desired = r->config.scan_rate_rad_s;
    if (r->state == TS_RESEARCH_LOCAL) {
        float e = ts_wrap_deg(s->flight.yaw_deg - r->local_center_deg);
        if (e >= r->config.local_half_span_deg) r->local_direction = -1;
        if (e <= -r->config.local_half_span_deg) r->local_direction = 1;
        desired = (float)r->local_direction * r->config.local_rate_rad_s;
    }
    const TargetSearchSector *g = &r->authorization.sector;
    float speed_cap = r->config.scan_rate_rad_s;
    if (g->enabled) {
        float e = ts_wrap_deg(s->flight.yaw_deg - g->center_deg);
        if (r->state == TS_RESEARCH_LOCAL) {
            float center = ts_wrap_deg(r->local_center_deg - g->center_deg);
            center = fmaxf(g->left_deg, fminf(g->right_deg, center));
            float left = fmaxf(g->left_deg, center - r->config.local_half_span_deg);
            float right = fminf(g->right_deg, center + r->config.local_half_span_deg);
            if (e >= right - g->boundary_margin_deg) r->local_direction = -1;
            if (e <= left + g->boundary_margin_deg) r->local_direction = 1;
            desired = (float)r->local_direction * r->config.local_rate_rad_s;
        }
        if (r->state == TS_RESEARCH_SCAN) {
            desired = (r->sector_right_reached ? -1.0f : 1.0f) * r->config.scan_rate_rad_s;
        }
        float remaining = desired < 0.0f ? e - g->left_deg : g->right_deg - e;
        remaining = fmaxf(0.0f, remaining - g->boundary_margin_deg);
        speed_cap = sqrtf(2.0f * r->config.yaw_accel_rad_s2 * remaining * 0.01745329252f);
        if (desired > speed_cap) desired = speed_cap;
        if (desired < -speed_cap) desired = -speed_cap;
    }
    if (elapsed > r->config.max_tick_us) elapsed = r->config.max_tick_us;
    float limit = r->config.yaw_accel_rad_s2 * (float)elapsed * 0.000001f;
    float change = desired - r->rate_rad_s;
    if (change > limit) change = limit;
    if (change < -limit) change = -limit;
    r->rate_rad_s += change;
    if (g->enabled) {
        float e = ts_wrap_deg(s->flight.yaw_deg - g->center_deg);
        float remaining = r->rate_rad_s < 0.0f ? e - g->left_deg : g->right_deg - e;
        speed_cap = sqrtf(2.0f * r->config.yaw_accel_rad_s2 *
            fmaxf(0.0f, remaining - g->boundary_margin_deg) * 0.01745329252f);
        r->rate_rad_s = fmaxf(-speed_cap, fminf(speed_cap, r->rate_rad_s));
        r->report.motion.sector = *g;
    }
    r->report.motion.valid = 1;
    r->report.motion.epoch = r->authorization.epoch;
    r->report.motion.request_id = r->authorization.request_id;
    r->report.motion.lease_version = r->authorization.lease_version;
    r->report.motion.yaw_rate_rad_s = r->rate_rad_s;
}

/* Drive a single request through its internal stages. Public purpose conversion
 * requires a new transition ID; ordinary facts cannot change or restart it. */
int target_research_step(TargetResearch *r, const SensorSnapshot *s,
                          const TargetMonitorReport *m, const TargetSearchCoordination *co,
                          uint64_t now, TargetResearchReport *out)
{
    if (!r || !r->initialized || !s || !m || !co || !out || !now) return -1;
    const TargetSearchAuthorization *a = &co->authorization;
    uint64_t elapsed = r->last_now_us && now >= r->last_now_us ? now - r->last_now_us : 0;
    int reversed = r->last_now_us && now < r->last_now_us;
    if (a->request_id && (a->request_id != r->authorization.request_id ||
        !ts_epoch_equal(a->epoch, r->authorization.epoch))) {
        TargetSearchConfig config = r->config;
        target_research_init(r, &config, r->filter, r->filter_context);
        r->authorization = *a;
        r->state = TS_RESEARCH_WAIT_READY;
        r->admission_deadline_us = ts_deadline(now, r->config.admission_us, a->deadline_us);
    }
    r->last_now_us = now;
    memset(&r->report.motion, 0, sizeof(r->report.motion));
    r->report.ready_to_execute = r->report.conversion_requested = r->report.withdraw_proposal = 0;
    r->report.epoch = a->epoch;
    r->report.request_id = a->request_id;
    if (!a->request_id) { r->state = TS_RESEARCH_IDLE; goto done; }
    if (co->handoff.request_id == a->request_id && co->handoff.proposal_id == r->report.proposal_id &&
        r->report.proposal_id && co->handoff.state == TS_HANDOFF_COMMITTED) {
        r->state = TS_RESEARCH_SUCCESS; goto done;
    }
    if (reversed || now >= a->global_deadline_us) {
        if (now >= a->global_deadline_us) r->report.failure_reason = TS_FAILURE_FLIGHT_TIMEOUT;
        r->state = TS_RESEARCH_EXPIRED; goto done;
    }
    if (now >= a->deadline_us || co->state == TS_REQUEST_EXHAUSTED) {
        if (co->state == TS_REQUEST_EXHAUSTED)
            r->report.failure_reason = co->failure_reason;
        else r->report.failure_reason = TS_FAILURE_REQUEST_TIMEOUT;
        r->state = TS_RESEARCH_EXHAUSTED; goto done;
    }
    if (co->state == TS_REQUEST_CANCELLED || co->state == TS_REQUEST_DENIED) {
        r->state = TS_RESEARCH_ABORTED; goto done;
    }
    if (co->state == TS_REQUEST_EXPIRED) { r->state = TS_RESEARCH_EXPIRED; goto done; }
    if (!a->valid || !s->search.search_allowed || !s->search.healthy || !m->vision_available ||
        !ts_epoch_equal(a->epoch, s->search.epoch) || !ts_epoch_equal(m->epoch, a->epoch) ||
        s->search.owner != TS_OWNER_SEARCH ||
        (s->search.phase != TS_PHASE_SEARCH && s->search.phase != TS_PHASE_PREPARE) ||
        s->search.permit_version != a->permit_version || s->search.actual_request_id != a->request_id ||
        s->search.actual_lease_version != a->lease_version ||
        !ts_fresh(s->search.timestamp_us, now, r->config.context_age_us) ||
        !ts_flight_ready(s, &r->config, now) ||
        !ts_sector_valid(&a->sector, s->search.yaw_reference, now) ||
        !ts_sector_contains(&a->sector, s->flight.yaw_deg)) {
        if (r->state != TS_RESEARCH_PAUSED) r->resume_state = r->state;
        r->state = TS_RESEARCH_PAUSED;
        r->rate_rad_s = 0.0f;
        goto done;
    }
    if (a->purpose != r->authorization.purpose && a->transition_id <= r->transition_id) {
        r->state = TS_RESEARCH_ABORTED; goto done;
    }
    int conversion = a->transition_id > r->transition_id;
    int renewed = r->lease_version != a->lease_version;
    r->authorization = *a;
    if (renewed) {
        r->lease_version = a->lease_version;
        r->admission_deadline_us = ts_deadline(now, r->config.admission_us, a->deadline_us);
        reset_reference(r, s);
        if (r->state == TS_RESEARCH_PAUSED) r->state = r->resume_state;
        r->confirm_count = 0;
        r->candidate_first_us = r->candidate_last_us = 0;
        r->confirmed = 0;
        r->report.proposal_id = r->report.proposal_deadline_us = 0;
        if (r->state == TS_RESEARCH_HANDOFF || r->state == TS_RESEARCH_MOTION_WAIT)
            r->state = TS_RESEARCH_CONFIRM;
    } else if (r->yaw_reference != s->search.yaw_reference) {
        r->state = TS_RESEARCH_ABORTED; goto done;
    }
    if (!s->search.hold_ready || s->search.hold_lease_version != a->lease_version) {
        if (now >= r->admission_deadline_us) { r->state = TS_RESEARCH_ABORTED; goto done; }
        if (conversion) {
            r->state = TS_RESEARCH_WAIT_READY;
            r->confirmed = 0;
            r->confirm_count = 0;
            r->candidate.id = 0;
            r->report.proposal_id = r->report.proposal_deadline_us = 0;
        }
        r->report.motion.valid = r->report.motion.rebuild_reference = 1;
        r->report.motion.epoch = a->epoch;
        r->report.motion.request_id = a->request_id;
        r->report.motion.lease_version = a->lease_version;
        goto done;
    }
    if (r->state == TS_RESEARCH_WAIT_READY || conversion) {
        if (conversion) {
            r->report.expansion_requested = 0;
            r->last_yaw_deg = s->flight.yaw_deg;
            r->unwrapped_deg = r->min_yaw_deg = r->max_yaw_deg = 0.0f;
        }
        r->confirmed = 0;
        r->report.proposal_id = 0;
        r->candidate.id = 0;
        begin_search(r, m, now);
        /* Acknowledgement follows the actual phase entry, including delayed hold. */
        r->transition_id = a->transition_id;
    }
    if (r->state == TS_RESEARCH_PAUSED) goto done;
    if (co->restored_event_id && co->restored_event_id != r->restored_event_id &&
        m->status == TS_OBS_VISIBLE && !m->loss_latched) {
        const TargetCandidate *original = ts_find(m, a->original_id, r->config.min_confidence);
        if (original) {
            r->restored_event_id = co->restored_event_id;
            if (r->candidate.id != original->id ||
                (r->state != TS_RESEARCH_MOTION_WAIT && r->state != TS_RESEARCH_HANDOFF)) {
                if (r->candidate.id != original->id) {
                    r->state = r->state == TS_RESEARCH_LOCAL || r->state == TS_RESEARCH_SHORT_WAIT ?
                        r->state : TS_RESEARCH_SCAN;
                    r->report.proposal_id = 0;
                    begin_candidate(r, original, now);
                }
                r->candidate = *original;
                r->confirmed = 1;
                r->motion_deadline_us = ts_deadline(now, r->config.motion_wait_us,
                                                   r->candidate_deadline_us);
                r->state = TS_RESEARCH_MOTION_WAIT;
            }
        }
    }
    float step = ts_wrap_deg(s->flight.yaw_deg - r->last_yaw_deg);
    r->last_yaw_deg = s->flight.yaw_deg;
    r->unwrapped_deg += step;
    if (r->unwrapped_deg < r->min_yaw_deg) r->min_yaw_deg = r->unwrapped_deg;
    if (r->unwrapped_deg > r->max_yaw_deg) r->max_yaw_deg = r->unwrapped_deg;
    if (a->sector.enabled) record_sector_coverage(r, m);
    else r->report.covered_deg = r->max_yaw_deg - r->min_yaw_deg;
    if (r->report.proposal_id && co->handoff.proposal_id == r->report.proposal_id &&
        co->handoff.request_id == a->request_id && co->handoff.state > TS_HANDOFF_COMMITTED) {
        if (r->confirmed && now >= r->motion_deadline_us) {
            motion_timeout(r);
            goto done;
        } else if (co->handoff.state == TS_HANDOFF_WITHDRAWN && now < r->candidate_deadline_us) {
            r->report.proposal_id = r->report.proposal_deadline_us = 0;
            r->confirmed = 0;
            r->confirm_count = 0;
            r->candidate_first_us = r->candidate_last_us = 0;
            r->recheck_deadline_us = ts_deadline(now, r->config.candidate_recheck_us,
                                                r->candidate_deadline_us);
            r->state = TS_RESEARCH_RECHECK;
        } else if (co->handoff.state == TS_HANDOFF_REJECTED ||
                   co->handoff.state == TS_HANDOFF_TIMEOUT) return_to_source(r);
        else fail_candidate(r);
    }
    if (r->state == TS_RESEARCH_SHORT_WAIT && now >= a->short_deadline_us)
        begin_search(r, m, now);
    if (a->purpose == TS_PURPOSE_B && !m->memory_valid &&
        r->state != TS_RESEARCH_WAIT_TRANSITION) {
        r->transition_deadline_us = ts_deadline(now, r->config.transition_wait_us, a->deadline_us);
        r->state = TS_RESEARCH_WAIT_TRANSITION;
    }
    int sector_done = 0;
    if (a->sector.enabled && r->state == TS_RESEARCH_SCAN) {
        float e = ts_wrap_deg(s->flight.yaw_deg - a->sector.center_deg);
        if (e >= a->sector.right_deg - a->sector.boundary_margin_deg)
            r->sector_right_reached = 1;
        if (r->sector_right_reached && e <= a->sector.left_deg + a->sector.boundary_margin_deg)
            r->sector_left_reached = 1;
        sector_done = r->sector_right_reached && r->sector_left_reached;
    }
    if ((r->state == TS_RESEARCH_LOCAL && (now >= r->local_deadline_us ||
         (!a->sector.enabled && r->report.covered_deg >= 2.0f * r->config.local_half_span_deg))) ||
        (r->state == TS_RESEARCH_SCAN && (now >= r->scan_deadline_us || sector_done ||
         (!a->sector.enabled && r->report.covered_deg >= 360.0f))))
        range_exhausted(r, now);
    if (r->state == TS_RESEARCH_WAIT_TRANSITION) {
        r->report.conversion_requested = 1;
        if (now >= r->transition_deadline_us) r->state = TS_RESEARCH_EXHAUSTED;
    }
    if (r->state == TS_RESEARCH_SCAN || r->state == TS_RESEARCH_LOCAL || r->state == TS_RESEARCH_SHORT_WAIT) {
        const TargetCandidate *v = select_candidate(r, s, m);
        if (v) begin_candidate(r, v, now);
    }
    if (r->state == TS_RESEARCH_CONFIRM || r->state == TS_RESEARCH_RECHECK)
        validate_candidate(r, m, now);
    if (r->state == TS_RESEARCH_RECHECK && now >= r->recheck_deadline_us) fail_candidate(r);
    if (r->state == TS_RESEARCH_MOTION_WAIT || r->state == TS_RESEARCH_HANDOFF) {
        const TargetCandidate *v = ts_find(m, r->candidate.id, r->config.min_confidence);
        int valid_target = v && (v->id != a->original_id || m->vision.original_relation == TS_MATCH_ORIGINAL);
        if (now >= r->motion_deadline_us || now >= r->candidate_deadline_us) {
            motion_timeout(r);
        } else if (!valid_target) {
            r->confirmed = 0;
            r->confirm_count = 0;
            r->candidate_first_us = r->candidate_last_us = 0;
            if (r->report.proposal_id) r->report.withdraw_proposal = 1;
            else {
                r->recheck_deadline_us = ts_deadline(now, r->config.candidate_recheck_us,
                                                    r->candidate_deadline_us);
                r->state = TS_RESEARCH_RECHECK;
            }
        } else if (ts_motion_ready(s, &r->config, now) &&
                   fabsf(r->rate_rad_s) <= r->config.ready_yaw_rate_rad_s) {
            if (!r->report.proposal_id) {
                r->report.proposal_id = ++r->proposal_sequence;
                r->report.proposal_lease_version = a->lease_version;
                r->report.proposal_deadline_us = ts_deadline(now, r->config.handoff_us,
                                                             r->motion_deadline_us);
            }
            r->state = TS_RESEARCH_HANDOFF;
            r->report.ready_to_execute = 1;
        } else r->state = TS_RESEARCH_MOTION_WAIT;
    }
    if (r->state < TS_RESEARCH_SUCCESS) request_motion(r, s, elapsed);
done:
    r->report.state = r->state;
    r->report.purpose = r->authorization.purpose;
    r->report.transition_id = r->transition_id;
    r->report.candidate_deadline_us = r->candidate_deadline_us;
    r->report.motion_deadline_us = r->motion_deadline_us;
    r->report.target_confirmed = r->confirmed && m->vision_available &&
        ts_find(m, r->candidate.id, r->config.min_confidence) != NULL &&
        r->state != TS_RESEARCH_PAUSED && r->state < TS_RESEARCH_SUCCESS;
    r->report.candidate = r->candidate;
    *out = r->report;
    return 0;
}

/* Expose the resident result through the existing task interface. The public
 * runtime must compose hold/yaw and arbitrate safety before any MSP output. */
static int task_step(void *context, const SensorSnapshot *s, uint64_t now, MissionStepOutput *out)
{
    TargetResearch *r = context;
    if (!r || !r->initialized || r->last_now_us != now ||
        (r->report.motion.valid && !ts_epoch_equal(r->report.epoch, s->search.epoch))) return -1;
    out->state = r->state == TS_RESEARCH_SUCCESS ? MISSION_STATE_SUCCEEDED :
        r->state == TS_RESEARCH_ABORTED ? MISSION_STATE_ABORTED :
        r->state >= TS_RESEARCH_EXHAUSTED ? MISSION_STATE_FAILED :
        r->report.request_id ? MISSION_STATE_RUNNING : MISSION_STATE_IDLE;
    out->fault_code = r->state >= TS_RESEARCH_EXHAUSTED ? (int)r->state : 0;
    out->search_motion = r->report.motion;
    out->request_position_hold = out->search_motion.valid;
    return 0;
}

/* Construct a callback bound to state owned by the shared search service. */
MissionTask target_research_mission_task(TargetResearch *r)
{
    MissionTask task = {"target_research", r, task_step};
    return task;
}
