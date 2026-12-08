#include "search_coordinator.h"
#include <string.h>

/* Active includes paused and not-yet-authorized requests; their identity is
 * retained across updates, safety interruption and explicit purpose conversion. */
static int active(const SearchCoordinator *c)
{ return c->output.state == TS_REQUEST_ACTIVE || c->output.state == TS_REQUEST_PAUSED; }

/* Initialize only protocol state. No takeoff or health state is inferred here. */
int search_coordinator_init(SearchCoordinator *c, const TargetSearchConfig *config)
{
    if (!c || !ts_config_valid(config)) return -1;
    TargetSearchConfig copy = *config;
    memset(c, 0, sizeof(*c));
    c->config = copy;
    c->initialized = 1;
    return 0;
}

/* Query immutable recent decisions, namespaced by request and proposal IDs.
 * Old replies can be answered without restoring any previous permission. */
int search_coordinator_decision(const SearchCoordinator *c, uint64_t request,
                                uint64_t proposal, TargetHandoffDecision *out)
{
    if (!c || !out || !request || !proposal) return -1;
    for (unsigned i = 0; i < TARGET_SEARCH_DECISIONS_MAX; ++i)
        if (c->decisions[i].request_id == request &&
            c->decisions[i].proposal_id == proposal) {
            *out = c->decisions[i];
            return 1;
        }
    return 0;
}

/* Finalize a handoff once and retain its decision. Current physical ownership
 * remains input fact except for the coordinator's explicit committed publication. */
static void decide(SearchCoordinator *c, TargetHandoffState state, TargetSearchOwner owner)
{
    TargetHandoffDecision *h = &c->output.handoff;
    if (h->state != TS_HANDOFF_PENDING) return;
    h->state = state;
    h->owner = owner;
    h->wait_motion = 0;
    c->decisions[c->decision_cursor++ % TARGET_SEARCH_DECISIONS_MAX] = *h;
}

/* Revoke a search lease before any request completion or external task switch. */
static void finish(SearchCoordinator *c, TargetSearchRequestState state,
                    TargetSearchOwner owner)
{
    decide(c, TS_HANDOFF_WITHDRAWN, owner);
    c->output.authorization.valid = 0;
    c->output.state = state;
}

/* Stored request/flight/pause clocks do not depend on the latest context being
 * fresh. Run before every context-related early return, preserving terminal
 * decisions and giving total-flight expiry priority over local timeouts. */
static int expire_active_request(SearchCoordinator *c, uint64_t now, TargetSearchOwner owner)
{
    if (!active(c)) return 0;
    TargetSearchRequestState state = TS_REQUEST_EXHAUSTED;
    if (c->clock_fault || (c->global_deadline_us && now >= c->global_deadline_us)) {
        state = TS_REQUEST_EXPIRED;
        c->output.failure_reason = TS_FAILURE_FLIGHT_TIMEOUT;
    } else if (now >= c->output.authorization.deadline_us) {
        c->output.failure_reason = TS_FAILURE_REQUEST_TIMEOUT;
    } else if (c->output.state == TS_REQUEST_PAUSED && now >= c->pause_deadline_us) {
        c->output.failure_reason = TS_FAILURE_PAUSE_TIMEOUT;
    } else return 0;
    finish(c, state, owner);
    return 1;
}

/* Preserve the request/purpose/deadlines but invalidate old motion immediately.
 * Healthy data alone cannot resume a lease under the revoked permit version. */
static void suspend(SearchCoordinator *c, const TargetSearchContext *ctx, uint64_t now)
{
    if (ctx->permit_version > c->blocked_permit) c->blocked_permit = ctx->permit_version;
    if (c->output.authorization.permit_version > c->blocked_permit)
        c->blocked_permit = c->output.authorization.permit_version;
    if (c->output.state != TS_REQUEST_PAUSED)
        c->pause_deadline_us = ts_deadline(now, c->config.pause_us,
                                           c->output.authorization.deadline_us);
    decide(c, TS_HANDOFF_WITHDRAWN, ctx->owner);
    c->output.authorization.valid = 0;
    c->output.state = TS_REQUEST_PAUSED;
}

/* Pair result and release from exactly the execution named by current context.
 * Recovered impact without an explicit completed-target result keeps original. */
static int execution_update(SearchCoordinator *c, const TargetSearchContext *ctx)
{
    if (!ctx->execution_id) return 0;
    if (!ts_epoch_equal(ctx->execution_epoch, ctx->epoch)) return 0;
    if (ctx->execution_id != c->execution_id) {
        c->execution_id = ctx->execution_id;
        c->execution_result = c->execution_returned = c->execution_completed = 0;
    }
    if (ctx->result_execution_id == c->execution_id) {
        c->execution_result = 1;
        c->execution_completed = ctx->executed_target_complete;
    }
    if (ctx->returned_execution_id == c->execution_id) c->execution_returned = 1;
    if (c->execution_result && c->execution_returned &&
        c->finished_execution_id != c->execution_id) {
        c->finished_execution_id = c->execution_id;
        return 1;
    }
    return 0;
}

/* Select A/B/C once at creation. Ordinary facts never enter this path for an
 * active request; completed-target exclusion is explicit and separate from loss. */
static void create_request(SearchCoordinator *c, const TargetSearchContext *ctx,
                            const TargetMonitorReport *m, int completed, uint64_t now)
{
    TargetSearchAuthorization *a = &c->output.authorization;
    memset(&c->output, 0, sizeof(c->output));
    a->epoch = ctx->epoch;
    a->request_id = ++c->request_sequence;
    a->created_us = now;
    a->global_deadline_us = c->global_deadline_us;
    a->deadline_us = ts_deadline(now, c->config.request_us, c->global_deadline_us);
    a->original_id = completed ? 0 : ctx->original_id;
    a->excluded_id = completed ? ctx->original_id : 0;
    a->return_owner = ctx->return_owner;
    a->purpose = completed ? TS_PURPOSE_C : !ctx->original_id ? TS_PURPOSE_A :
        m->loss_latched && m->memory_valid ? TS_PURPOSE_B : TS_PURPOSE_C;
    a->sector = ctx->sector;
    a->short_deadline_us = m->missing_first_us ?
        ts_deadline(m->missing_first_us, c->config.short_window_us, a->deadline_us) : now;
    c->admission_deadline_us = ts_deadline(now, c->config.admission_us, a->deadline_us);
    c->output.state = TS_REQUEST_ACTIVE;
}

/* Register and adjudicate a proposed handoff using this tick's target facts.
 * Withdrawal/invalidity precedes acceptance. Motion waiting retains its deadline. */
static void handoff_step(SearchCoordinator *c, const SensorSnapshot *s,
                          const TargetMonitorReport *m, const TargetResearchReport *r,
                          uint64_t now)
{
    TargetSearchAuthorization *a = &c->output.authorization;
    TargetHandoffDecision *h = &c->output.handoff;
    uint64_t validity = a->global_deadline_us;
    uint64_t limits[] = {a->deadline_us, r->proposal_deadline_us,
                         r->candidate_deadline_us, r->motion_deadline_us};
    for (unsigned i = 0; i < sizeof(limits) / sizeof(limits[0]); ++i)
        if (limits[i] < validity) validity = limits[i];
    if (r->proposal_id && r->proposal_lease_version == a->lease_version &&
        r->request_id == a->request_id &&
        ts_epoch_equal(r->epoch, a->epoch) && h->state != TS_HANDOFF_PENDING) {
        TargetHandoffDecision old;
        if (search_coordinator_decision(c, a->request_id, r->proposal_id, &old) == 1) {
            *h = old;
            return;
        }
        memset(h, 0, sizeof(*h));
        h->request_id = a->request_id;
        h->proposal_id = r->proposal_id;
        h->candidate_id = r->candidate.id;
        h->epoch = a->epoch;
        h->deadline_us = validity;
        h->state = TS_HANDOFF_PENDING;
        h->owner = s->search.owner;
    }
    if (h->state != TS_HANDOFF_PENDING) return;
    int belongs = r->request_id == a->request_id && r->proposal_id == h->proposal_id;
    /* Subsequent messages may tighten validity, never extend a registered offer. */
    if (belongs && validity < h->deadline_us) h->deadline_us = validity;
    const TargetCandidate *v = ts_find(m, h->candidate_id, c->config.min_confidence);
    if (!v || (belongs && (r->withdraw_proposal ||
        r->proposal_lease_version != a->lease_version)) ||
        (a->purpose == TS_PURPOSE_B && h->candidate_id != a->original_id) ||
        (h->candidate_id == s->search.original_id && m->vision.original_relation != TS_MATCH_ORIGINAL) ||
        !a->valid || s->search.owner != TS_OWNER_SEARCH ||
        s->search.actual_request_id != a->request_id ||
        s->search.actual_lease_version != a->lease_version) {
        decide(c, TS_HANDOFF_WITHDRAWN, s->search.owner);
        return;
    }
    if (now >= h->deadline_us) { decide(c, TS_HANDOFF_TIMEOUT, s->search.owner); return; }
    if (s->search.reply_request_id != a->request_id ||
        s->search.reply_proposal_id != h->proposal_id ||
        !ts_epoch_equal(s->search.reply_epoch, a->epoch)) return;
    if (s->search.reply == TS_REPLY_REJECT) {
        decide(c, TS_HANDOFF_REJECTED, s->search.owner);
        return;
    }
    if (s->search.reply == TS_REPLY_ACCEPT) {
        if (!ts_motion_ready(s, &c->config, now)) { h->wait_motion = 1; return; }
        decide(c, TS_HANDOFF_COMMITTED, a->return_owner);
        a->valid = 0;
        c->output.state = TS_REQUEST_SUCCEEDED;
    }
}

/* Search-only public arbitration: immutable flight deadline, one request,
 * explicit conversion, versioned regrant, paired execution return and handoff.
 * Health/recovery and actual control composition are supplied by the public app. */
int search_coordinator_step(SearchCoordinator *c, const SensorSnapshot *s,
                            const TargetMonitorReport *m, const TargetResearchReport *r,
                            uint64_t now, TargetSearchCoordination *out)
{
    if (!c || !c->initialized || !s || !m || !r || !out || !now) return -1;
    const TargetSearchContext *ctx = &s->search;
    c->output.request_release = c->output.establish_hold = 0;
    /* Mode deadlines can tighten, but never extend, an already issued offer. */
    if (ctx->outer_deadline_us) {
        TargetSearchAuthorization *issued = &c->output.authorization;
        if (c->global_deadline_us && ctx->outer_deadline_us < c->global_deadline_us)
            c->global_deadline_us = ctx->outer_deadline_us;
        if (issued->request_id && ctx->outer_deadline_us < issued->deadline_us)
            issued->deadline_us = ctx->outer_deadline_us;
        if (issued->request_id && ctx->outer_deadline_us < issued->global_deadline_us)
            issued->global_deadline_us = ctx->outer_deadline_us;
    }
    if (expire_active_request(c, now, ctx->owner)) goto done;
    if (ctx->epoch.flight > c->flight_id) {
        if (!ctx->airborne || !ctx->takeoff_us || ctx->takeoff_us > now ||
            (c->takeoff_us && ctx->takeoff_us <= c->takeoff_us)) {
            if (active(c)) {
                if (c->global_deadline_us && now >= c->global_deadline_us)
                    finish(c, TS_REQUEST_EXPIRED, ctx->owner);
                else suspend(c, ctx, now);
            }
            goto done;
        }
        TargetSearchConfig config = c->config;
        search_coordinator_init(c, &config);
        c->flight_id = ctx->epoch.flight;
    }
    if (c->last_now_us && now < c->last_now_us) c->clock_fault = 1;
    c->last_now_us = now;
    if (ts_epoch_older(ctx->epoch, c->epoch)) {
        if (active(c)) {
            if (c->global_deadline_us && now >= c->global_deadline_us)
                finish(c, TS_REQUEST_EXPIRED, ctx->owner);
            else suspend(c, ctx, now);
        }
        goto done;
    }
    if (!c->takeoff_us && ctx->takeoff_us && ctx->takeoff_us <= now) {
        c->takeoff_us = ctx->takeoff_us;
        c->global_deadline_us = ts_deadline(c->takeoff_us, c->config.flight_budget_us, UINT64_MAX);
    }
    if (ctx->outer_deadline_us && c->global_deadline_us &&
        ctx->outer_deadline_us < c->global_deadline_us)
        c->global_deadline_us = ctx->outer_deadline_us;
    if (c->takeoff_us && ctx->takeoff_us != c->takeoff_us) c->clock_fault = 1;
    if (!ts_epoch_equal(c->epoch, ctx->epoch)) {
        if (active(c)) finish(c, TS_REQUEST_CANCELLED, ctx->owner);
        c->epoch = ctx->epoch;
        c->last_navigation_id = c->last_demand_id = c->last_restored_id = 0;
        c->execution_id = c->finished_execution_id = 0;
    }
    if (c->clock_fault || (c->global_deadline_us && now >= c->global_deadline_us)) {
        if (active(c) || c->output.state == TS_REQUEST_NONE)
            finish(c, TS_REQUEST_EXPIRED, ctx->owner);
        goto done;
    }
    if (!ts_fresh(ctx->timestamp_us, now, c->config.context_age_us) ||
        !ts_epoch_equal(m->epoch, ctx->epoch)) {
        if (active(c)) suspend(c, ctx, now);
        goto done;
    }
    if (ctx->session_managed && !ctx->session_enabled) {
        if (active(c)) finish(c, TS_REQUEST_CANCELLED, ctx->owner);
        goto done;
    }
    int execution_done = execution_update(c, ctx);
    int execution_wait = ctx->execution_id && c->finished_execution_id != ctx->execution_id;
    if (execution_done && active(c)) finish(c, TS_REQUEST_CANCELLED, ctx->owner);
    if (!ctx->airborne || (!ctx->departure_optional && !ctx->departure_complete) || !ctx->epoch.flight ||
        !c->global_deadline_us) {
        if (active(c)) finish(c, TS_REQUEST_CANCELLED, ctx->owner);
        goto done;
    }
    if (!active(c)) {
        int navigation_new = ctx->navigation_request_id &&
                             ts_epoch_equal(ctx->navigation_epoch, ctx->epoch) &&
                             ctx->navigation_request_id != c->last_navigation_id;
        int demand_new = m->demand_active && m->demand_id != c->last_demand_id;
        int may_search = !ctx->original_id || m->loss_latched ||
            (ctx->allow_early_c && ctx->reselect_policy == TS_POLICY_ALLOW);
        if (!(navigation_new || execution_done || (demand_new && may_search))) goto done;
        if (!may_search && !(execution_done && c->execution_completed)) goto done;
        if (ctx->original_id && !m->memory_valid && ctx->reselect_policy != TS_POLICY_ALLOW &&
            !(execution_done && c->execution_completed)) goto done;
        c->last_navigation_id = ctx->navigation_request_id;
        c->last_demand_id = m->demand_id;
        create_request(c, ctx, m, execution_done && c->execution_completed, now);
    }
    TargetSearchAuthorization *a = &c->output.authorization;
    if (now >= a->deadline_us) { finish(c, TS_REQUEST_EXHAUSTED, ctx->owner); goto done; }
    if (ctx->owner == TS_OWNER_SAFETY || ctx->phase == TS_PHASE_RECOVERY ||
        !ctx->healthy || !ctx->search_allowed || !m->vision_available ||
        !ts_flight_ready(s, &c->config, now) ||
        !ts_sector_valid(&ctx->sector, ctx->yaw_reference, now) ||
        !ts_sector_contains(&ctx->sector, s->flight.yaw_deg)) {
        suspend(c, ctx, now);
        if (now >= c->pause_deadline_us) finish(c, TS_REQUEST_EXHAUSTED, ctx->owner);
        goto done;
    }
    if (a->valid && ctx->permit_version < a->permit_version) {
        suspend(c, ctx, now);
        goto done;
    }
    if (a->valid && ctx->permit_version > a->permit_version) {
        decide(c, TS_HANDOFF_WITHDRAWN, ctx->owner);
        a->valid = 0;
    }
    /* A changed grant needs a new public permit. Never silently replace bounds
     * or center under a lease which may already have produced a handoff. */
    if (a->sector.enabled != ctx->sector.enabled) {
        finish(c, TS_REQUEST_DENIED, ctx->owner); goto done;
    }
    if (a->sector.enabled && (ctx->sector.grant_id != a->sector.grant_id ||
        ctx->sector.center_deg != a->sector.center_deg ||
        ctx->sector.left_deg != a->sector.left_deg ||
        ctx->sector.right_deg != a->sector.right_deg ||
        ctx->sector.yaw_reference != a->sector.yaw_reference ||
        ctx->sector.purpose_c != a->sector.purpose_c ||
        ctx->sector.deadline_us != a->sector.deadline_us ||
        ctx->sector.boundary_margin_deg != a->sector.boundary_margin_deg)) {
        if (ctx->permit_version <= a->permit_version) {
            suspend(c, ctx, now); goto done;
        }
        if (ctx->sector.grant_id <= a->sector.grant_id) {
            finish(c, TS_REQUEST_DENIED, ctx->owner); goto done;
        }
    }
    if (c->output.state == TS_REQUEST_PAUSED &&
        (ctx->permit_version <= c->blocked_permit || now >= c->pause_deadline_us)) {
        if (now >= c->pause_deadline_us) finish(c, TS_REQUEST_EXHAUSTED, ctx->owner);
        goto done;
    }
    if (m->restored_event_id && m->restored_event_id != c->last_restored_id &&
        !m->loss_latched && m->status == TS_OBS_VISIBLE && a->original_id == ctx->original_id) {
        c->last_restored_id = m->restored_event_id;
        if (ctx->owner != TS_OWNER_SEARCH) {
            finish(c, TS_REQUEST_CANCELLED, ctx->owner);
            goto done;
        }
        decide(c, TS_HANDOFF_WITHDRAWN, ctx->owner);
        c->output.restored_event_id = m->restored_event_id;
    }
    int same_report = r->request_id == a->request_id && ts_epoch_equal(r->epoch, a->epoch);
    int recovering_original = c->output.restored_event_id && m->status == TS_OBS_VISIBLE &&
                              !m->loss_latched && a->original_id == ctx->original_id;
    int convert = !recovering_original && ((a->purpose == TS_PURPOSE_B && !m->memory_valid) ||
                  (same_report && r->conversion_requested && a->purpose != TS_PURPOSE_C));
    if (convert) {
        if (ctx->reselect_policy == TS_POLICY_DENY) {
            finish(c, TS_REQUEST_DENIED, ctx->owner); goto done;
        }
        if (ctx->reselect_policy == TS_POLICY_ALLOW &&
            (!ctx->sector.enabled || ctx->sector.purpose_c)) {
            if (a->sector.enabled && a->purpose == TS_PURPOSE_A &&
                ctx->sector.center_deg == a->sector.center_deg &&
                ctx->sector.yaw_reference == a->sector.yaw_reference &&
                ctx->sector.left_deg >= a->sector.left_deg &&
                ctx->sector.right_deg <= a->sector.right_deg) {
                finish(c, TS_REQUEST_EXHAUSTED, ctx->owner); goto done;
            }
            decide(c, TS_HANDOFF_WITHDRAWN, ctx->owner);
            a->purpose = TS_PURPOSE_C;
            a->transition_id = ++c->transition_sequence;
        }
    }
    if (same_report && (r->state == TS_RESEARCH_EXHAUSTED ||
        r->state == TS_RESEARCH_EXPIRED || r->state == TS_RESEARCH_ABORTED)) {
        c->output.failure_reason = r->failure_reason;
        finish(c, r->state == TS_RESEARCH_EXPIRED ? TS_REQUEST_EXPIRED : TS_REQUEST_EXHAUSTED,
                 ctx->owner);
        goto done;
    }
    if ((ctx->phase != TS_PHASE_SEARCH && ctx->phase != TS_PHASE_PREPARE) || execution_wait ||
        (ctx->owner != TS_OWNER_HOLD && ctx->owner != TS_OWNER_NONE && ctx->owner != TS_OWNER_SEARCH)) {
        if (a->valid) suspend(c, ctx, now);
        c->output.request_release = ctx->phase != TS_PHASE_COMMIT && ctx->interruptible;
        if (now >= c->admission_deadline_us) finish(c, TS_REQUEST_DENIED, ctx->owner);
        goto done;
    }
    if (!a->valid) {
        if (!ctx->permit_version || ctx->permit_version <= c->blocked_permit) goto done;
        a->lease_version = ++c->lease_sequence;
        a->permit_version = ctx->permit_version;
        a->sector = ctx->sector;
        if (a->sector.enabled && a->sector.deadline_us < a->deadline_us)
            a->deadline_us = a->sector.deadline_us;
        a->valid = 1;
        c->output.state = TS_REQUEST_ACTIVE;
        c->admission_deadline_us = ts_deadline(now, c->config.admission_us, a->deadline_us);
    }
    c->output.establish_hold = !ctx->hold_ready || ctx->hold_lease_version != a->lease_version;
    if (ctx->owner != TS_OWNER_SEARCH || ctx->actual_request_id != a->request_id ||
        ctx->actual_lease_version != a->lease_version || c->output.establish_hold) {
        if (now >= c->admission_deadline_us) finish(c, TS_REQUEST_DENIED, ctx->owner);
        goto done;
    }
    handoff_step(c, s, m, r, now);
done:
    *out = c->output;
    return 0;
}
