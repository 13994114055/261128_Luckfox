#include "midterm_assessment.h"
#include <math.h>
#include <string.h>

/* Draft budgets are host-development defaults. Geometry and return altitude
 * are explicit inputs and cannot be inferred from the target's center height. */
int midterm_assessment_config_default(MidtermAssessmentConfig *c,
                                      MidtermScene scene, float height)
{
    if (!c || (scene != MA_SCENE_ONE && scene != MA_SCENE_TWO) ||
        !isfinite(height) || height <= 0.0f) return -1;
    memset(c, 0, sizeof(*c));
    c->scene = scene;
    c->return_height_m = height;
    c->initial_half_span_deg = 30.0f;
    c->expanded_half_span_deg = 45.0f;
    c->feedback_age_us = 200000;
    c->cleanup_reserve_us = 15000000;
    c->cleanup_budget_us = 25000000;
    c->preflight_us = c->takeoff_us = c->departure_us = 5000000;
    c->prepare_us = 10000000;
    c->align_us = 5000000;
    c->execution_us = 10000000;
    c->recovery_us = 5000000;
    c->release_us = 3000000;
    c->return_us = 12000000;
    c->landing_us = 10000000;
    return 0;
}

/* Structural validation does not claim the configured altitude or timing is
 * feasible for an aircraft. Public scene checks and final arbitration own that. */
static int config_valid(const MidtermAssessmentConfig *c)
{
    return c && (c->scene == MA_SCENE_ONE || c->scene == MA_SCENE_TWO) &&
        isfinite(c->return_height_m) && c->return_height_m > 0.0f &&
        isfinite(c->initial_half_span_deg) && c->initial_half_span_deg > 0.0f &&
        isfinite(c->expanded_half_span_deg) &&
        c->expanded_half_span_deg >= c->initial_half_span_deg &&
        c->expanded_half_span_deg <= 90.0f && c->feedback_age_us &&
        c->cleanup_reserve_us < MIDTERM_ASSESSMENT_DURATION_US &&
        c->cleanup_budget_us && c->preflight_us && c->takeoff_us &&
        c->departure_us && c->prepare_us && c->align_us && c->execution_us &&
        c->recovery_us && c->release_us && c->return_us && c->landing_us;
}

/* Scene normals follow the fixed launch-to-target frame. Both scene variants
 * describe the same target concept and carry no detector or motor settings. */
static void set_geometry(MidtermGeometry *g, MidtermScene scene)
{
    memset(g, 0, sizeof(*g));
    g->scene = scene;
    g->target_center_m[0] = scene == MA_SCENE_ONE ? 5.0f : 10.0f;
    g->target_center_m[2] = scene == MA_SCENE_ONE ? 1.2f : 0.9f;
    g->plane_angle_deg = scene == MA_SCENE_ONE ? 75.0f : 27.5f;
    g->entry_elevation_deg = scene == MA_SCENE_ONE ? 15.0f : -62.5f;
    g->outward_normal[0] = scene == MA_SCENE_ONE ? -0.965925826f : -0.461748613f;
    g->outward_normal[2] = scene == MA_SCENE_ONE ? -0.258819045f : 0.887010833f;
    for (unsigned i = 0; i < 3; ++i) g->entry_direction[i] = -g->outward_normal[i];
    g->judgement_x_m = g->target_center_m[0] - 1.0f;
}

/* Initialize a mode instance without changing public authority or hardware.
 * Scene/parameters remain locked for the lifetime of this assessment instance. */
int midterm_assessment_init(MidtermAssessment *m, const MidtermAssessmentConfig *c,
                            const TargetSearchConfig *search_config,
                            target_candidate_filter_fn filter, void *filter_context)
{
    if (!m || !config_valid(c) || !ts_config_valid(search_config)) return -1;
    MidtermAssessmentConfig copy = *c;
    TargetSearchConfig sc = *search_config;
    memset(m, 0, sizeof(*m));
    m->config = copy;
    m->landing_action = MA_ACTION_LAND_IN_PLACE;
    set_geometry(&m->geometry, copy.scene);
    if (target_search_service_init(&m->search, &sc, filter, filter_context)) return -1;
    m->initialized = 1;
    return 0;
}

/* Distinguish scoring phases from independent safety cleanup. Recovery still
 * spends scoring time, while release/return/landing may run after expiry. */
static int scoring_phase(MidtermPhase p)
{ return p >= MA_PREFLIGHT && p <= MA_SUSPENDED; }

/* Revoke the stored request as well as its publication. Its old feedback can
 * never complete a replacement; the caller retains the existing phase budget. */
static void cancel_action(MidtermAssessment *m)
{
    if (m->report.action.valid) m->report.cancelled_action_id = m->report.action.request_id;
    memset(&m->report.action, 0, sizeof(m->report.action));
}

/* A terminal action is cancelled explicitly before a replacement is published.
 * Repeated polling of the new phase does not allocate another request or budget. */
static void enter_phase(MidtermAssessment *m, MidtermPhase phase, uint64_t now,
                         uint64_t budget)
{
    cancel_action(m);
    m->phase = phase;
    m->phase_entered = 0;
    if (phase == MA_ALIGN) m->alignment_bound = 0;
    if (phase == MA_COMPLETE || phase == MA_FAILED) m->cleanup_waiting_resume = 0;
    uint64_t cap = scoring_phase(phase) ? m->report.deadline_us : m->report.cleanup_deadline_us;
    m->phase_deadline_us = ts_deadline(now, budget, cap ? cap : UINT64_MAX);
}

/* Close scoring once; cleanup has a separate, fixed deadline and cannot reopen
 * the sixty-second window, even after a public restart or target reappearance. */
static void begin_cleanup(MidtermAssessment *m, MidtermReason reason, uint64_t now)
{
    if (m->report.scoring_closed) return;
    if (m->phase == MA_SUSPENDED) m->cleanup_waiting_resume = 1;
    m->report.scoring_closed = m->report.public_finish_required = 1;
    m->report.reason = reason;
    m->report.cleanup_deadline_us = ts_deadline(now, m->config.cleanup_budget_us, UINT64_MAX);
    m->search_session = 0;
    enter_phase(m, MA_RELEASE, now, m->config.release_us);
}

/* Check source freshness and the fixed scene reference; a freshly polled stale
 * action reply cannot assert current position, attitude, or safe landing facts. */
static int public_fresh(const MidtermAssessment *m, const SensorSnapshot *s, uint64_t now)
{
    return ts_fresh(s->assessment.timestamp_us, now, m->config.feedback_age_us) &&
        ts_fresh(s->search.timestamp_us, now, m->search.monitor.config.context_age_us);
}

/* Feedback is accepted only for the immutable action it echoes. A late result
 * from an earlier takeoff/navigation/landing never completes the current phase. */
static int feedback_matches(const MidtermAssessment *m, const SensorSnapshot *s, uint64_t now)
{
    const MidtermActionRequest *a = &m->report.action;
    const MidtermActionFeedback *f = &s->assessment.feedback;
    return a->valid && f->assessment_id == a->assessment_id && f->request_id == a->request_id &&
        f->action == a->action && f->scene_reference == a->scene_reference &&
        ts_epoch_equal(f->epoch, a->epoch) && now < a->deadline_us &&
        ts_fresh(f->timestamp_us, now, m->config.feedback_age_us);
}

/* Publish one public action. A zero scene reference is permitted only before
 * readiness; coordinate-dependent actions are gated by their calling phase. */
static void publish_action(MidtermAssessment *m, const SensorSnapshot *s, MidtermAction action)
{
    if (m->report.action.valid) return;
    MidtermActionRequest *a = &m->report.action;
    a->valid = 1;
    a->assessment_id = m->report.assessment_id;
    a->request_id = ++m->action_sequence;
    a->deadline_us = m->phase_deadline_us;
    a->scene_reference = m->scene_reference;
    a->epoch = s->search.epoch;
    a->action = action;
    a->geometry = m->geometry;
    a->sector_half_span_deg = m->config.initial_half_span_deg;
    if (action == MA_ACTION_RETURN) {
        a->waypoint_valid = 1;
        a->waypoint_m[2] = m->config.return_height_m;
    }
    if (action == MA_ACTION_ALIGN) {
        a->heading_valid = 1;
        a->yaw_reference = s->search.sector.yaw_reference;
        a->sector_grant_id = s->search.sector.grant_id;
        a->heading_deg = ts_wrap_deg(s->search.sector.center_deg + s->search.sector.left_deg);
        a->sector_half_span_deg = (s->search.sector.right_deg - s->search.sector.left_deg) * 0.5f;
        m->alignment_sector = s->search.sector;
        m->alignment_permit_version = s->search.permit_version;
        m->alignment_bound = 1;
    }
    m->phase_entered = 1;
}

/* Evaluate the public sector against this locked scene mode. A denied or
 * absent expansion is not converted into an implicit full-circle scan. */
static int sector_ready(const MidtermAssessment *m, const SensorSnapshot *s, uint64_t now)
{
    const TargetSearchSector *g = &s->search.sector;
    float half = g->purpose_c ? m->config.expanded_half_span_deg : m->config.initial_half_span_deg;
    return g->enabled && ts_sector_valid(g, s->search.yaw_reference, now) &&
        g->left_deg >= -half && g->right_deg <= half;
}

/* Compare the frozen grant payload, not only the requested heading. Bounds,
 * frame, expiry and braking margin all belong to the public authorization. */
static int same_sector(const TargetSearchSector *a, const TargetSearchSector *b)
{
    return a->grant_id == b->grant_id && a->yaw_reference == b->yaw_reference &&
        a->center_deg == b->center_deg && a->left_deg == b->left_deg &&
        a->right_deg == b->right_deg && a->deadline_us == b->deadline_us &&
        a->boundary_margin_deg == b->boundary_margin_deg && a->purpose_c == b->purpose_c;
}

/* Current prerequisites revoke obsolete navigation before its feedback is read.
 * A changed alignment needs a newer grant and permit; unchanged-grant permission
 * renewal also creates a new action, within the original alignment deadline. */
static int reconcile_navigation(MidtermAssessment *m, const SensorSnapshot *s, uint64_t now)
{
    if (m->phase != MA_PREPARE && m->phase != MA_ALIGN) return 1;
    const MidtermPublicState *p = &s->assessment;
    if (!p->scene_ready || !p->pose_valid || !p->heading_valid ||
        p->scene_reference != m->scene_reference ||
        (m->phase == MA_ALIGN && !sector_ready(m, s, now))) {
        cancel_action(m);
        return 0;
    }
    if (m->report.action.valid && !ts_epoch_equal(m->report.action.epoch, s->search.epoch))
        cancel_action(m);
    if (m->phase == MA_ALIGN && m->alignment_bound) {
        const TargetSearchSector *g = &s->search.sector;
        int same = same_sector(g, &m->alignment_sector);
        if (!same || s->search.permit_version != m->alignment_permit_version) {
            cancel_action(m);
            if (s->search.permit_version <= m->alignment_permit_version ||
                g->grant_id < m->alignment_sector.grant_id ||
                (!same && g->grant_id <= m->alignment_sector.grant_id)) return 0;
        }
    }
    return 1;
}

/* Request a local safety finish when return/landing conditions are uncertain.
 * The public layer decides what action is physically available; no thrust or
 * ground detection is invented by the search strategy. */
static void choose_landing(MidtermAssessment *m, const SensorSnapshot *s, uint64_t now,
                             int home_arrival)
{
    MidtermPhase phase = s->assessment.local_hold_valid && s->assessment.landing_area_valid ?
        MA_LAND : MA_SAFE_FINISH;
    m->landing_action = home_arrival && m->config.hangar_enabled && phase == MA_LAND ?
        MA_ACTION_LAND_HANGAR : MA_ACTION_LAND_IN_PLACE;
    enter_phase(m, phase, now, m->config.landing_us);
}

/* Gather executor result and control release independently for one new execution.
 * A target loss during EXECUTE/COMMIT is observation only, never a search takeover. */
static void execution_tick(MidtermAssessment *m, const SensorSnapshot *s, uint64_t now)
{
    const TargetSearchContext *c = &s->search;
    if (c->execution_request_id != m->execution_request_id ||
        c->execution_proposal_id != m->execution_proposal_id ||
        !ts_epoch_equal(c->execution_epoch, m->execution_epoch)) return;
    if (!m->execution_id && c->execution_id &&
        ts_epoch_equal(c->execution_epoch, c->epoch)) m->execution_id = c->execution_id;
    if (!m->execution_id || c->execution_id != m->execution_id ||
        !ts_epoch_equal(c->execution_epoch, c->epoch)) return;
    if (c->result_execution_id == m->execution_id && !m->execution_result) {
        m->execution_result = 1;
        m->execution_complete = c->executed_target_complete;
    }
    if (c->returned_execution_id == m->execution_id) m->execution_returned = 1;
    if (!m->execution_result || !m->execution_returned || !s->assessment.stable ||
        c->owner == TS_OWNER_EXECUTOR || c->owner == TS_OWNER_SAFETY) return;
    m->finished_execution_id = m->execution_id;
    if (m->execution_complete || !s->assessment.retry_allowed)
        begin_cleanup(m, MA_REASON_FINISHED, now);
    else {
        m->execution_id = 0;
        m->execution_result = m->execution_returned = m->execution_complete = 0;
        enter_phase(m, MA_PREPARE, now, m->config.prepare_us);
    }
}

/* Advance after real feedback only. Each operation has one bounded request;
 * phase expiry is checked by the caller before same-tick completion feedback. */
static void advance_phase(MidtermAssessment *m, const SensorSnapshot *s, uint64_t now)
{
    const MidtermPublicState *p = &s->assessment;
    const TargetSearchContext *c = &s->search;
    if (!reconcile_navigation(m, s, now)) return;
    int match = feedback_matches(m, s, now);
    int complete = match && p->feedback.status == MA_FEEDBACK_COMPLETE;
    if (match && p->feedback.status == MA_FEEDBACK_FAILED) {
        if (scoring_phase(m->phase)) begin_cleanup(m, MA_REASON_DEPENDENCY, now);
        else if (m->phase == MA_RETURN) choose_landing(m, s, now, 0);
        else if (m->phase != MA_SAFE_FINISH) enter_phase(m, MA_SAFE_FINISH, now, m->config.landing_us);
        return;
    }
    switch (m->phase) {
    case MA_PREFLIGHT:
        publish_action(m, s, MA_ACTION_PREFLIGHT);
        if (complete && p->preflight_ready && p->scene_ready && p->scene_reference &&
            p->scene_reference == m->scene_reference)
            enter_phase(m, MA_TAKEOFF, now, m->config.takeoff_us);
        break;
    case MA_TAKEOFF:
        publish_action(m, s, MA_ACTION_TAKEOFF);
        if (complete && c->airborne) {
            if (m->config.hangar_enabled && p->origin == MA_ORIGIN_HANGAR)
                enter_phase(m, MA_DEPARTURE, now, m->config.departure_us);
            else enter_phase(m, MA_PREPARE, now, m->config.prepare_us);
        }
        break;
    case MA_DEPARTURE:
        publish_action(m, s, MA_ACTION_DEPARTURE);
        if (complete && c->departure_complete)
            enter_phase(m, MA_PREPARE, now, m->config.prepare_us);
        break;
    case MA_PREPARE:
        publish_action(m, s, MA_ACTION_PREPARE);
        if (complete && p->feedback.position_reached)
            enter_phase(m, MA_ALIGN, now, m->config.align_us);
        break;
    case MA_ALIGN:
        publish_action(m, s, MA_ACTION_ALIGN);
        if (complete && p->feedback.position_reached && p->feedback.height_reached &&
            p->feedback.stable_duration_met && p->stable && c->hold_ready &&
            m->report.action.yaw_reference == c->yaw_reference &&
            m->report.action.sector_grant_id == c->sector.grant_id &&
            fabsf(ts_wrap_deg(m->report.action.heading_deg -
                c->sector.center_deg - c->sector.left_deg)) < 0.0001f &&
            fabsf(ts_wrap_deg(s->flight.yaw_deg - m->report.action.heading_deg)) <=
                c->sector.boundary_margin_deg && ts_flight_ready(s, &m->search.monitor.config, now)) {
            m->search_session = 1;
            enter_phase(m, MA_SEARCH, now, m->search.monitor.config.request_us);
        }
        break;
    case MA_EXECUTION:
        execution_tick(m, s, now);
        break;
    case MA_RELEASE:
        publish_action(m, s, MA_ACTION_RELEASE);
        if (complete && p->stable && c->owner != TS_OWNER_EXECUTOR && c->owner != TS_OWNER_SAFETY) {
            if (p->pose_valid && p->return_path_valid && p->scene_reference == m->scene_reference)
                enter_phase(m, MA_RETURN, now, m->config.return_us);
            else choose_landing(m, s, now, 0);
        }
        break;
    case MA_RETURN:
        if (!p->pose_valid || !p->return_path_valid || p->scene_reference != m->scene_reference) {
            choose_landing(m, s, now, 0); break;
        }
        publish_action(m, s, MA_ACTION_RETURN);
        if (complete && p->feedback.position_reached && p->feedback.height_reached &&
            p->feedback.stable_duration_met && p->stable) choose_landing(m, s, now, 1);
        break;
    case MA_LAND:
        if (!p->local_hold_valid || !p->landing_area_valid) {
            enter_phase(m, MA_SAFE_FINISH, now, m->config.landing_us); break;
        }
        publish_action(m, s, m->landing_action);
        if (complete && p->landed && p->disarmed &&
            (m->landing_action != MA_ACTION_LAND_HANGAR || p->hangar_landed)) {
            enter_phase(m, MA_COMPLETE, now, 1);
            m->report.public_finish_required = 0;
        }
        break;
    case MA_SAFE_FINISH:
        publish_action(m, s, MA_ACTION_SAFE_FINISH);
        if (complete && p->landed && p->disarmed) {
            enter_phase(m, MA_COMPLETE, now, 1);
            m->report.public_finish_required = 0;
        }
        break;
    default: break;
    }
}

/* A start event is consumed once. Repeated/new event IDs cannot reset this
 * instance; resuming after a restart requires the original trustworthy start. */
static void accept_start(MidtermAssessment *m, const SensorSnapshot *s, uint64_t now)
{
    const MidtermPublicState *p = &s->assessment;
    if (m->phase != MA_IDLE || !public_fresh(m, s, now) || !p->start_id ||
        !p->start_us || p->start_us > now) return;
    m->report.assessment_id = p->start_id;
    m->report.start_us = p->start_us;
    m->report.deadline_us = ts_deadline(p->start_us, MIDTERM_ASSESSMENT_DURATION_US, UINT64_MAX);
    m->scene_reference = p->scene_reference;
    if (s->search.airborne) {
        begin_cleanup(m, MA_REASON_DEPENDENCY, now); return;
    }
    if ((!m->config.hangar_enabled && p->origin == MA_ORIGIN_HANGAR) ||
        p->origin > MA_ORIGIN_FIELD || !m->scene_reference) {
        begin_cleanup(m, MA_REASON_CONFIG, now); return;
    }
    enter_phase(m, MA_PREFLIGHT, now, m->config.preflight_us);
}

/* High-priority clocks/cancellation/safety run before search coordination and
 * before action completion. A safety pause requires a new public resume token. */
static void pre_tick(MidtermAssessment *m, const SensorSnapshot *s, uint64_t now)
{
    int reversed = m->last_now_us && now < m->last_now_us;
    m->last_now_us = now;
    m->report.cancelled_action_id = 0;
    accept_start(m, s, now);
    if (!m->report.assessment_id || m->phase == MA_COMPLETE || m->phase == MA_FAILED) return;
    int fresh = public_fresh(m, s, now);
    if (fresh && s->assessment.resume_version > m->resume_version_seen)
        m->resume_version_seen = s->assessment.resume_version;
    int disturbed = !fresh || s->search.owner == TS_OWNER_SAFETY ||
        s->search.phase == TS_PHASE_RECOVERY || !s->search.healthy;
    if (reversed) {
        begin_cleanup(m, MA_REASON_CLOCK, now);
        m->report.reason = MA_REASON_CLOCK;
        enter_phase(m, MA_FAILED, now, 1);
        return;
    }
    if (scoring_phase(m->phase)) {
        if (now >= m->report.deadline_us) begin_cleanup(m, MA_REASON_TIME, now);
        else if (fresh && s->assessment.cancel) begin_cleanup(m, MA_REASON_CANCELLED, now);
        else if (fresh && s->assessment.finish_requested) begin_cleanup(m, MA_REASON_FINISHED, now);
        else if (m->report.deadline_us - now <= m->config.cleanup_reserve_us ||
                 (fresh && !s->assessment.power_allows_task)) begin_cleanup(m, MA_REASON_BUDGET, now);
        else if (now >= m->phase_deadline_us) begin_cleanup(m, MA_REASON_DEPENDENCY, now);
    }
    if (m->report.scoring_closed) {
        if (now >= m->report.cleanup_deadline_us) {
            enter_phase(m, MA_FAILED, now, 1); return;
        }
        if (now >= m->phase_deadline_us) {
            if (m->phase == MA_RETURN) choose_landing(m, s, now, 0);
            else if (m->phase != MA_SAFE_FINISH) enter_phase(m, MA_SAFE_FINISH, now, m->config.landing_us);
            else { enter_phase(m, MA_FAILED, now, 1); return; }
        }
        if (disturbed) {
            cancel_action(m);
            m->cleanup_waiting_resume = 1;
            if (m->resume_version_seen > m->blocked_resume_version)
                m->blocked_resume_version = m->resume_version_seen;
            return;
        }
        if (m->cleanup_waiting_resume) {
            if (!s->assessment.recovery_complete ||
                s->assessment.resume_version <= m->blocked_resume_version ||
                s->assessment.resume_version < m->resume_version_seen) return;
            m->cleanup_waiting_resume = 0;
        }
        if (s->assessment.landed && s->assessment.disarmed &&
            (m->landing_action != MA_ACTION_LAND_HANGAR ||
             s->assessment.hangar_landed || m->phase == MA_SAFE_FINISH)) {
            enter_phase(m, MA_COMPLETE, now, 1);
            m->report.public_finish_required = 0;
            return;
        }
        advance_phase(m, s, now);
        return;
    }
    if (disturbed && m->phase != MA_SUSPENDED) {
        m->resume_phase = m->phase;
        m->blocked_resume_version = m->resume_version_seen;
        uint64_t old_deadline = m->phase_deadline_us;
        m->resume_deadline_us = old_deadline;
        enter_phase(m, MA_SUSPENDED, now, m->config.recovery_us);
        if (old_deadline < m->phase_deadline_us) m->phase_deadline_us = old_deadline;
        return;
    }
    if (m->phase == MA_SUSPENDED) {
        if (disturbed || !s->assessment.recovery_complete ||
            s->assessment.resume_version <= m->blocked_resume_version) return;
        if (!s->search.airborne) {
            if (!s->assessment.retry_allowed || s->assessment.origin != MA_ORIGIN_FIELD) return;
            enter_phase(m, MA_PREFLIGHT, now, m->config.preflight_us);
        } else if (m->resume_phase == MA_EXECUTION) {
            enter_phase(m, MA_EXECUTION, now, m->config.execution_us);
        } else enter_phase(m, MA_PREPARE, now, m->config.prepare_us);
        if (m->resume_deadline_us < m->phase_deadline_us)
            m->phase_deadline_us = m->resume_deadline_us;
        return;
    }
    advance_phase(m, s, now);
}

/* Narrow permissions without granting new ones. The no-hangar path skips its
 * prerequisite explicitly and never forges departure_complete or flight state. */
static void constrain_search(MidtermAssessment *m, SensorSnapshot *s, uint64_t now)
{
    TargetSearchContext *c = &s->search;
    c->session_managed = 1;
    c->session_enabled = m->search_session && !m->report.scoring_closed;
    c->require_live_vision = 1;
    c->departure_optional = !m->config.hangar_enabled || s->assessment.origin != MA_ORIGIN_HANGAR;
    c->outer_deadline_us = m->report.deadline_us;
    int permitted = m->phase == MA_SEARCH && public_fresh(m, s, now) &&
        s->assessment.pose_valid && s->assessment.heading_valid &&
        s->assessment.scene_ready && s->assessment.candidate_set_ready &&
        s->assessment.scene_reference == m->scene_reference &&
        sector_ready(m, s, now) && now < m->report.deadline_us;
    if (!permitted) c->search_allowed = 0;
}

/* Observe in every phase, then consume current search outcomes. No navigation
 * completion, handoff acknowledgement or actual owner is synthesized here. */
int midterm_assessment_observe(void *context, SensorSnapshot *s, uint64_t now)
{
    MidtermAssessment *m = context;
    if (!m || !m->initialized || !s || !now) return -1;
    pre_tick(m, s, now);
    constrain_search(m, s, now);
    if (target_search_service_observe(&m->search, s, now)) return -1;
    m->report.vision_unavailable = !s->target_observation.vision_available;
    m->report.target_confirmed = m->search.research.report.target_confirmed;
    m->report.ready_to_execute = m->search.research.report.ready_to_execute;
    if (m->phase == MA_SEARCH) {
        if (s->search_coordination.handoff.state == TS_HANDOFF_COMMITTED) {
            m->search_session = 0;
            m->execution_id = 0;
            m->execution_result = m->execution_returned = m->execution_complete = 0;
            m->execution_request_id = s->search_coordination.handoff.request_id;
            m->execution_proposal_id = s->search_coordination.handoff.proposal_id;
            m->execution_epoch = s->search_coordination.handoff.epoch;
            enter_phase(m, MA_EXECUTION, now, m->config.execution_us);
        } else if (s->search_coordination.state >= TS_REQUEST_CANCELLED ||
                   m->search.research.state >= TS_RESEARCH_EXHAUSTED)
            begin_cleanup(m, MA_REASON_SEARCH_EXHAUSTED, now);
    }
    if (m->search_session && !m->report.scoring_closed &&
        s->search_coordination.state >= TS_REQUEST_CANCELLED)
        begin_cleanup(m, MA_REASON_SEARCH_EXHAUSTED, now);
    constrain_search(m, s, now);
    if (m->report.scoring_closed && s->search_coordination.authorization.valid) {
        if (search_coordinator_step(&m->search.coordinator, s, &s->target_observation,
            &m->search.research.report, now, &s->search_coordination)) return -1;
    }
    m->report.phase = m->phase;
    if (m->phase != MA_SEARCH) m->report.ready_to_execute = 0;
    if (m->report.scoring_closed) m->report.target_confirmed = 0;
    return 0;
}

/* Publish the resident state through MissionTask. Raw control stays invalid;
 * a public resolver must consume/validate the action and compose any hold/yaw. */
static int assessment_task_step(void *context, const SensorSnapshot *s, uint64_t now,
                                MissionStepOutput *out)
{
    MidtermAssessment *m = context;
    if (!m || !m->initialized || m->last_now_us != now) return -1;
    out->assessment = m->report;
    if (!public_fresh(m, s, now) || s->search.owner == TS_OWNER_SAFETY ||
        s->search.phase == TS_PHASE_RECOVERY || !s->search.healthy)
        out->assessment.action.valid = 0;
    out->state = m->phase == MA_IDLE ? MISSION_STATE_IDLE :
        m->phase == MA_COMPLETE ? MISSION_STATE_SUCCEEDED :
        m->phase == MA_FAILED ? MISSION_STATE_FAILED : MISSION_STATE_RUNNING;
    if (m->phase == MA_SEARCH) {
        out->search_motion = m->search.research.report.motion;
        out->request_position_hold = out->search_motion.valid;
    }
    out->request_landing = out->assessment.action.valid &&
        (out->assessment.action.action == MA_ACTION_LAND_IN_PLACE ||
         out->assessment.action.action == MA_ACTION_LAND_HANGAR);
    out->fault_code = m->phase == MA_FAILED ? (int)m->report.reason : 0;
    return 0;
}

/* Bind state owned by the caller; installing this task alone is insufficient:
 * the matching resident observer and public final resolver are also required. */
MissionTask midterm_assessment_mission_task(MidtermAssessment *m)
{
    MissionTask task = {"midterm_assessment", m, assessment_task_step};
    return task;
}
