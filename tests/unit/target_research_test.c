#include "target_search_service.h"
#include "target_search_fixture.h"
#include <stdio.h>

typedef struct { TargetSearchService service; TargetSearchConfig config; } Fixture;

/* Each scenario owns fresh strategy/protocol state and synthetic timing. */
static void init(Fixture *f)
{
    f->config = test_config();
    assert(target_search_service_init(&f->service, &f->config, NULL, NULL) == 0);
}

/* Simulate public acknowledgement of the previously issued search lease and
 * hold reference. Individual tests override these facts for interruptions. */
static SensorSnapshot input(Fixture *f, unsigned ms, uint64_t original, uint64_t seen)
{
    SensorSnapshot s = test_snapshot(ms, original, seen);
    const TargetSearchAuthorization *a = &f->service.coordinator.output.authorization;
    if (a->valid) {
        s.search.owner = TS_OWNER_SEARCH;
        s.search.actual_request_id = a->request_id;
        s.search.actual_lease_version = s.search.hold_lease_version = a->lease_version;
    }
    return s;
}

/* Execute the real monitor/coordinator/research chain without hardware output. */
static TargetResearchReport tick(Fixture *f, SensorSnapshot s)
{
    assert(target_search_service_observe(&f->service, &s, s.timestamp_us) == 0);
    return f->service.research.report;
}

/* Complete the candidate evidence and deceleration portions of initial search. */
static TargetResearchReport prepare_handoff(Fixture *f)
{
    tick(f, input(f, 0, 0, 0));
    tick(f, input(f, 50, 0, 0));
    tick(f, input(f, 100, 0, 7));
    tick(f, input(f, 150, 0, 7));
    TargetResearchReport r = tick(f, input(f, 200, 0, 7));
    assert(r.target_confirmed && r.ready_to_execute && r.proposal_id);
    assert(r.state == TS_RESEARCH_HANDOFF);
    return r;
}

/* The receiver replies with the full version tuple, not just a reused integer. */
static void accept(SensorSnapshot *s, const TargetResearchReport *r)
{
    s->search.reply_request_id = r->request_id;
    s->search.reply_proposal_id = r->proposal_id;
    s->search.reply_epoch = r->epoch;
    s->search.reply = TS_REPLY_ACCEPT;
}

/* First search requires public departure, ownership and reference confirmation;
 * visual confirmation is not success until the handoff is publicly committed. */
static void test_initial_confirmation_and_commit(void)
{
    Fixture f;
    init(&f);
    SensorSnapshot s = input(&f, 0, 0, 0);
    s.search.departure_complete = 0;
    assert(!tick(&f, s).motion.valid);
    init(&f);
    TargetResearchReport r = prepare_handoff(&f);
    uint64_t request = r.request_id;
    s = input(&f, 250, 0, 7);
    accept(&s, &r);
    r = tick(&f, s);
    assert(r.state == TS_RESEARCH_SUCCESS && !r.motion.valid);
    assert(f.service.coordinator.output.state == TS_REQUEST_SUCCEEDED);
    TargetHandoffDecision decision;
    assert(search_coordinator_decision(&f.service.coordinator, request, r.proposal_id, &decision) == 1);
    assert(decision.state == TS_HANDOFF_COMMITTED && decision.owner == TS_OWNER_NAVIGATION);
    s = input(&f, 300, 0, 0);
    s.search.reply_request_id = request;
    s.search.reply_proposal_id = r.proposal_id;
    s.search.reply_epoch = r.epoch;
    s.search.reply = TS_REPLY_REJECT; /* Late reply cannot undo a commit. */
    tick(&f, s);
    assert(f.service.coordinator.output.handoff.state == TS_HANDOFF_COMMITTED);
}

/* Acceptance cannot win a same-tick target invalidation, and replayed capture
 * times cannot contribute extra confirmation samples or extend validation. */
static void test_atomic_withdraw_and_improvement(void)
{
    Fixture f;
    init(&f);
    TargetResearchReport r = prepare_handoff(&f);
    SensorSnapshot s = input(&f, 250, 0, 0);
    accept(&s, &r);
    r = tick(&f, s);
    assert(!r.ready_to_execute && r.state != TS_RESEARCH_SUCCESS);
    assert(f.service.coordinator.output.handoff.state == TS_HANDOFF_WITHDRAWN);
    tick(&f, input(&f, 300, 0, 0));
    tick(&f, input(&f, 350, 0, 0));
    r = tick(&f, input(&f, 400, 0, 7));
    assert(r.state == TS_RESEARCH_SCAN); /* Unchanged failed evidence is blocked. */
    s = input(&f, 450, 0, 7);
    s.vision.candidates[0].quality_revision = 2;
    r = tick(&f, s);
    assert(r.state == TS_RESEARCH_CONFIRM);
    s = input(&f, 475, 0, 7);
    s.vision.capture_us = TEST_TIME(450);
    s.vision.candidates[0].quality_revision = 2;
    r = tick(&f, s);
    assert(!r.target_confirmed);
}

/* Motion readiness can revoke preparation while retaining the same pending
 * proposal/deadline; a foreign-flight reply cannot submit the handoff. */
static void test_motion_wait_and_old_reply(void)
{
    Fixture f;
    init(&f);
    TargetResearchReport r = prepare_handoff(&f);
    uint64_t proposal = r.proposal_id, deadline = r.proposal_deadline_us;
    SensorSnapshot s = input(&f, 250, 0, 7);
    accept(&s, &r);
    s.search.reply_epoch.flight = 99;
    r = tick(&f, s);
    assert(r.state != TS_RESEARCH_SUCCESS);
    s = input(&f, 300, 0, 7);
    accept(&s, &r);
    s.search.handoff_motion_ready = 0;
    r = tick(&f, s);
    assert(r.state == TS_RESEARCH_MOTION_WAIT && !r.ready_to_execute);
    assert(r.proposal_id == proposal && r.proposal_deadline_us == deadline);
    assert(f.service.coordinator.output.handoff.wait_motion);
    s = input(&f, 350, 0, 7);
    accept(&s, &r);
    assert(tick(&f, s).state == TS_RESEARCH_SUCCESS);
}

/* No-original and original-loss facts cannot reselect purpose for an existing
 * request. In particular early C stays C when formal loss later becomes true. */
static void test_c_is_sticky(void)
{
    Fixture f;
    init(&f);
    SensorSnapshot s = input(&f, 0, 42, 42);
    s.search.navigation_request_id = 0;
    tick(&f, s);
    s = input(&f, 50, 42, 99);
    s.search.navigation_request_id = 0;
    s.search.allow_early_c = 1;
    TargetResearchReport r = tick(&f, s);
    uint64_t request = r.request_id;
    assert(r.purpose == TS_PURPOSE_C && !f.service.monitor.report.loss_latched);
    uint64_t deadline = f.service.coordinator.output.authorization.deadline_us;
    tick(&f, input(&f, 100, 42, 99));
    r = tick(&f, input(&f, 150, 42, 99));
    assert(f.service.monitor.report.loss_latched);
    assert(r.purpose == TS_PURPOSE_C && r.request_id == request && !r.transition_id);
    assert(f.service.coordinator.output.authorization.deadline_us == deadline);
    tick(&f, input(&f, 200, 42, 0));
    tick(&f, input(&f, 300, 42, 0));
    r = tick(&f, input(&f, 350, 42, 0));
    assert(r.purpose == TS_PURPOSE_C && r.request_id == request);
}

/* B waits only the remaining short window, keeps original-instance constraints,
 * and converts once to C after the public policy approves expired memory. */
static void test_b_conversion_and_short_remainder(void)
{
    Fixture f;
    init(&f);
    SensorSnapshot s = input(&f, 0, 42, 42);
    s.search.navigation_request_id = 0;
    tick(&f, s);
    s = input(&f, 50, 42, 0); s.search.navigation_request_id = 0; tick(&f, s);
    s = input(&f, 100, 42, 0); s.search.navigation_request_id = 0; tick(&f, s);
    s = input(&f, 150, 42, 0); s.search.navigation_request_id = 0;
    TargetResearchReport r = tick(&f, s);
    uint64_t request = r.request_id;
    assert(r.purpose == TS_PURPOSE_B);
    r = tick(&f, input(&f, 200, 42, 99));
    assert(r.state == TS_RESEARCH_SHORT_WAIT && !r.candidate.id);
    r = tick(&f, input(&f, 250, 42, 99));
    assert(r.state == TS_RESEARCH_LOCAL && !r.candidate.id);
    r = tick(&f, input(&f, 650, 42, 0));
    assert(r.purpose == TS_PURPOSE_C && r.request_id == request && r.transition_id);
    uint64_t transition = r.transition_id;
    uint64_t scan_deadline = f.service.research.scan_deadline_us;
    r = tick(&f, input(&f, 700, 42, 0));
    assert(r.transition_id == transition && f.service.research.scan_deadline_us == scan_deadline);
}

/* Pausing preserves request, purpose and budgets. Fresh health alone cannot
 * regrant under the old permit; a new permit and hold/owner ACK are required. */
static void test_pause_resume_preserves_identity(void)
{
    Fixture f;
    init(&f);
    tick(&f, input(&f, 0, 0, 0));
    TargetResearchReport r = tick(&f, input(&f, 50, 0, 0));
    uint64_t request = r.request_id;
    uint64_t deadline = f.service.coordinator.output.authorization.deadline_us;
    uint64_t phase_deadline = f.service.research.scan_deadline_us;
    SensorSnapshot s = input(&f, 100, 0, 0);
    s.search.owner = TS_OWNER_SAFETY;
    s.search.phase = TS_PHASE_RECOVERY;
    assert(!tick(&f, s).motion.valid);
    assert(!tick(&f, input(&f, 150, 0, 0)).motion.valid);
    s = input(&f, 200, 0, 0);
    s.search.permit_version = 2;
    tick(&f, s);
    s = input(&f, 250, 0, 0);
    s.search.permit_version = 2;
    s.search.yaw_reference = 2;
    r = tick(&f, s);
    assert(r.motion.valid && r.request_id == request && r.purpose == TS_PURPOSE_A);
    assert(f.service.coordinator.output.authorization.deadline_us == deadline);
    assert(f.service.research.scan_deadline_us == phase_deadline);
    assert(r.motion.lease_version > 1);
}

/* Coverage uses unwrapped heading range, not time or sum of absolute travel.
 * The first full 360 degrees reports the reserved expansion/exhaustion result. */
static void test_one_lap_and_oscillation(void)
{
    Fixture f;
    init(&f);
    tick(&f, input(&f, 0, 0, 0));
    tick(&f, input(&f, 50, 0, 0));
    float yaw[] = {90.0f, 179.0f, -90.0f, 0.0f};
    TargetResearchReport r;
    for (unsigned i = 0; i < 4; ++i) {
        SensorSnapshot s = input(&f, 100 + i * 50, 0, 0);
        s.flight.yaw_deg = yaw[i];
        r = tick(&f, s);
    }
    assert(r.state == TS_RESEARCH_EXHAUSTED && r.covered_deg >= 360.0f);
    assert(r.expansion_requested && !r.motion.valid);
    init(&f);
    tick(&f, input(&f, 0, 0, 0));
    tick(&f, input(&f, 50, 0, 0));
    for (unsigned i = 0; i < 8; ++i) {
        SensorSnapshot s = input(&f, 100 + i * 50, 0, 0);
        s.flight.yaw_deg = i % 2 ? 0.0f : 90.0f;
        r = tick(&f, s);
    }
    assert(r.state == TS_RESEARCH_SCAN && r.covered_deg == 90.0f);
}

/* An executor/COMMIT retains control while the monitor continues. A completed
 * execution requires its own matching result and release before next search. */
static void test_execution_pairing(void)
{
    Fixture f;
    init(&f);
    SensorSnapshot s = input(&f, 0, 42, 42);
    s.search.navigation_request_id = 0;
    tick(&f, s);
    for (unsigned ms = 50; ms <= 150; ms += 50) {
        s = input(&f, ms, 42, 0);
        s.search.navigation_request_id = 0;
        s.search.owner = TS_OWNER_EXECUTOR;
        s.search.phase = TS_PHASE_COMMIT;
        s.search.execution_id = 8;
        s.search.execution_epoch = s.search.epoch;
        assert(!tick(&f, s).motion.valid);
    }
    assert(f.service.monitor.report.loss_latched);
    s = input(&f, 200, 42, 0);
    s.search.execution_id = s.search.result_execution_id = 8;
    s.search.execution_epoch = s.search.epoch;
    s.search.returned_execution_id = 7; /* Different execution cannot pair. */
    s.search.executed_target_complete = 1;
    assert(!tick(&f, s).motion.valid);
    s = input(&f, 250, 42, 0);
    s.search.execution_id = s.search.returned_execution_id = 8;
    s.search.execution_epoch = s.search.epoch;
    TargetResearchReport r = tick(&f, s);
    assert(r.purpose == TS_PURPOSE_C);
    assert(f.service.coordinator.output.authorization.excluded_id == 42);
    r = tick(&f, input(&f, 300, 42, 42));
    assert(!r.candidate.id);
}

/* All requests in one flight inherit the same deadline, even when a new nav
 * request arrives. A distinct confirmed flight is required to create new time. */
static void test_global_deadline_and_takeoff_identity(void)
{
    Fixture f;
    init(&f);
    tick(&f, input(&f, 0, 0, 0));
    SensorSnapshot s = input(&f, 150000, 0, 0);
    s.search.navigation_request_id = 9;
    TargetResearchReport r = tick(&f, s);
    assert(r.state == TS_RESEARCH_EXPIRED && !r.motion.valid);
    uint64_t request = r.request_id;
    r = tick(&f, input(&f, 150100, 0, 0));
    assert(r.request_id == request && r.state == TS_RESEARCH_EXPIRED);
    s = input(&f, 151000, 0, 0);
    s.search.epoch.flight = 2;
    s.search.navigation_epoch = s.search.epoch;
    s.vision.epoch = s.search.epoch;
    s.search.takeoff_us = s.timestamp_us;
    s.search.owner = TS_OWNER_HOLD;
    r = tick(&f, s);
    assert(r.state != TS_RESEARCH_EXPIRED);
    init(&f);
    tick(&f, input(&f, 0, 0, 0));
    s = input(&f, 50, 0, 0);
    ++s.search.takeoff_us;
    assert(tick(&f, s).state == TS_RESEARCH_EXPIRED);
}

/* An original-restored event is an explicit preparation transition even during
 * C. Reuse monitor confirmation and do not rebuild the same window each tick. */
static void test_restored_original_preempts_candidate(void)
{
    Fixture f;
    init(&f);
    SensorSnapshot s = input(&f, 0, 42, 42);
    s.search.navigation_request_id = 0;
    tick(&f, s);
    s = input(&f, 50, 42, 99);
    s.search.allow_early_c = 1;
    s.search.navigation_request_id = 0;
    tick(&f, s);
    tick(&f, input(&f, 100, 42, 99));
    tick(&f, input(&f, 150, 42, 99));
    TargetResearchReport r;
    for (unsigned ms = 200; ms <= 300; ms += 50) {
        s = input(&f, ms, 42, 99);
        s.vision.count = 2;
        s.vision.candidates[1] = s.vision.candidates[0];
        s.vision.candidates[1].id = 42;
        s.vision.original_relation = TS_MATCH_ORIGINAL;
        r = tick(&f, s);
    }
    assert(f.service.monitor.report.restored_event_id);
    assert(r.candidate.id == 42 && r.target_confirmed && r.ready_to_execute);
    assert(r.purpose == TS_PURPOSE_C); /* Internal stage changes, purpose stays C. */
    uint64_t candidate_deadline = f.service.research.candidate_deadline_us;
    s = input(&f, 350, 42, 42);
    s.search.handoff_motion_ready = 0;
    tick(&f, s);
    assert(f.service.research.candidate_deadline_us == candidate_deadline);
}

/* Uncertain identity must time out rather than claim confirmation. Its explicit
 * A-to-C conversion is approved once and retains the initial scan deadline. */
static void test_uncertain_candidate_conversion(void)
{
    Fixture f;
    init(&f);
    tick(&f, input(&f, 0, 0, 0));
    tick(&f, input(&f, 50, 0, 0));
    uint64_t scan_deadline = f.service.research.scan_deadline_us;
    TargetResearchReport r;
    for (unsigned ms = 100; ms <= 500; ms += 50) {
        SensorSnapshot s = input(&f, ms, 0, 7);
        s.vision.candidates[0].identity_trusted = 0;
        r = tick(&f, s);
        assert(!r.target_confirmed);
    }
    assert(r.conversion_requested && r.state == TS_RESEARCH_WAIT_TRANSITION);
    r = tick(&f, input(&f, 550, 0, 7));
    assert(r.purpose == TS_PURPOSE_C && r.transition_id && !r.candidate.id);
    assert(f.service.research.scan_deadline_us == scan_deadline);
}

/* A pending B-to-C request stops dependence on expired target memory; explicit
 * denial cannot leave either the old sweep or a new C sweep running. */
static void test_conversion_pending_and_denied(void)
{
    Fixture f;
    init(&f);
    SensorSnapshot s = input(&f, 0, 42, 42);
    s.search.navigation_request_id = 0;
    tick(&f, s);
    for (unsigned ms = 50; ms <= 250; ms += 50) {
        s = input(&f, ms, 42, 0);
        s.search.navigation_request_id = 0;
        s.search.reselect_policy = TS_POLICY_PENDING;
        tick(&f, s);
    }
    s = input(&f, 650, 42, 0);
    s.search.reselect_policy = TS_POLICY_PENDING;
    TargetResearchReport r = tick(&f, s);
    assert(r.purpose == TS_PURPOSE_B && r.conversion_requested);
    assert(r.state == TS_RESEARCH_WAIT_TRANSITION);
    s = input(&f, 700, 42, 0);
    s.search.reselect_policy = TS_POLICY_DENY;
    r = tick(&f, s);
    assert(r.state == TS_RESEARCH_ABORTED && !r.motion.valid);
}

/* Goal-set policy remains injectable, with no hidden gate-number or geometry
 * rules. A denied candidate is observable but cannot become a selected target. */
static int reject_candidate(void *context, const TargetCandidate *v, const TargetSearchContext *mission)
{
    (void)context;
    assert(v->id && mission->epoch.flight);
    return 0;
}

/* Total expiry wins over simultaneous receiver acceptance. A changed upstream
 * permit must get a distinct lease rather than silently reuse stale ownership. */
static void test_deadline_race_and_policy_boundaries(void)
{
    Fixture f;
    init(&f);
    f.config.flight_budget_us = 250000;
    assert(target_search_service_init(&f.service, &f.config, NULL, NULL) == 0);
    TargetResearchReport r = prepare_handoff(&f);
    SensorSnapshot s = input(&f, 250, 0, 7);
    accept(&s, &r);
    r = tick(&f, s);
    assert(r.state == TS_RESEARCH_EXPIRED && !r.motion.valid);
    assert(f.service.coordinator.output.handoff.state != TS_HANDOFF_COMMITTED);
    init(&f);
    assert(target_search_service_init(&f.service, &f.config, reject_candidate, NULL) == 0);
    tick(&f, input(&f, 0, 0, 7));
    r = tick(&f, input(&f, 50, 0, 7));
    assert(r.state == TS_RESEARCH_SCAN && !r.candidate.id);
    uint64_t old_lease = r.motion.lease_version;
    s = input(&f, 100, 0, 7);
    s.search.permit_version = 2;
    assert(!tick(&f, s).motion.valid);
    s = input(&f, 150, 0, 7);
    s.search.permit_version = 2;
    r = tick(&f, s);
    assert(r.motion.valid && r.motion.lease_version > old_lease);
    s = input(&f, 200, 0, 7);
    s.search.permit_version = 1;
    assert(!tick(&f, s).motion.valid);
}

/* A stale context cannot roll authority backwards, erase the original request,
 * or reset the immutable takeoff origin. A valid newer permit may resume it. */
static void test_context_regression_does_not_restart_clock(void)
{
    Fixture f;
    init(&f);
    tick(&f, input(&f, 0, 0, 0));
    TargetResearchReport r = tick(&f, input(&f, 50, 0, 0));
    uint64_t request = r.request_id;
    uint64_t deadline = f.service.coordinator.global_deadline_us;
    SensorSnapshot s = input(&f, 100, 0, 0);
    memset(&s.search.epoch, 0, sizeof(s.search.epoch));
    s.vision.epoch = s.search.epoch;
    s.search.takeoff_us = 0;
    r = tick(&f, s);
    assert(!r.motion.valid && r.request_id == request);
    assert(f.service.coordinator.global_deadline_us == deadline);
    s = input(&f, 150, 0, 0);
    s.search.permit_version = 2;
    tick(&f, s);
    s = input(&f, 200, 0, 0);
    s.search.permit_version = 2;
    r = tick(&f, s);
    assert(r.request_id == request && r.motion.valid);
    assert(f.service.coordinator.global_deadline_us == deadline);
}

/* An approved purpose change stays pending while hold is unavailable. Only
 * entering the new search phase acknowledges its transition, exactly once. */
static void test_conversion_waits_for_hold_before_acknowledging(void)
{
    Fixture f;
    init(&f);
    f.config.admission_us = 1000000;
    assert(target_search_service_init(&f.service, &f.config, NULL, NULL) == 0);
    SensorSnapshot s = input(&f, 0, 42, 42);
    s.search.navigation_request_id = 0;
    tick(&f, s);
    for (unsigned ms = 50; ms <= 250; ms += 50) {
        s = input(&f, ms, 42, 0);
        s.search.navigation_request_id = 0;
        tick(&f, s);
    }
    uint64_t request = f.service.research.report.request_id;
    for (unsigned ms = 650; ms <= 700; ms += 50) {
        s = input(&f, ms, 42, 0);
        if (ms == 650) s.search.hold_ready = 0;
        else s.search.hold_lease_version = 0;
        TargetResearchReport r = tick(&f, s);
        assert(r.purpose == TS_PURPOSE_C && r.state == TS_RESEARCH_WAIT_READY);
        assert(r.motion.rebuild_reference && r.motion.yaw_rate_rad_s == 0.0f);
        assert(f.service.research.transition_id <
               f.service.coordinator.output.authorization.transition_id);
        assert(!f.service.research.scan_deadline_us && r.request_id == request);
    }
    TargetResearchReport r = tick(&f, input(&f, 750, 42, 0));
    assert(r.purpose == TS_PURPOSE_C && r.state == TS_RESEARCH_SCAN);
    assert(r.transition_id == f.service.coordinator.output.authorization.transition_id);
    uint64_t deadline = f.service.research.scan_deadline_us;
    uint64_t transition = r.transition_id;
    r = tick(&f, input(&f, 800, 42, 0));
    assert(r.request_id == request && r.transition_id == transition);
    assert(f.service.research.scan_deadline_us == deadline);
}

/* Motion expiry is public handoff validity, including the exact expiry tick.
 * A receiver cannot win merely because arbitration precedes research stepping. */
static void test_motion_deadline_precedes_receiver_acceptance(void)
{
    Fixture f;
    init(&f);
    f.config.motion_wait_us = 100000;
    f.config.candidate_us = 1000000;
    f.config.handoff_us = 500000;
    assert(target_search_service_init(&f.service, &f.config, NULL, NULL) == 0);
    TargetResearchReport r = prepare_handoff(&f);
    assert(r.proposal_deadline_us == f.service.research.motion_deadline_us);
    /* Even an oversized peer proposal cannot bypass the coordinator's raw caps. */
    f.service.research.report.proposal_deadline_us += 500000;
    r = tick(&f, input(&f, 250, 0, 7));
    assert(f.service.coordinator.output.handoff.deadline_us == r.motion_deadline_us);
    SensorSnapshot s = input(&f, 300, 0, 7);
    accept(&s, &r);
    r = tick(&f, s);
    assert(f.service.coordinator.output.handoff.state == TS_HANDOFF_TIMEOUT);
    assert(r.state != TS_RESEARCH_SUCCESS && !r.motion.valid);
    assert(r.failure_reason == TS_FAILURE_MOTION_TIMEOUT);
    assert(!f.service.research.failed_cursor);

    init(&f);
    f.config.motion_wait_us = 100000;
    f.config.candidate_us = 1000000;
    f.config.handoff_us = 500000;
    assert(target_search_service_init(&f.service, &f.config, NULL, NULL) == 0);
    r = prepare_handoff(&f);
    r = tick(&f, input(&f, 250, 0, 7));
    s = input(&f, 299, 0, 7);
    accept(&s, &r);
    assert(tick(&f, s).state == TS_RESEARCH_SUCCESS);
}

/* A trusted target does not fail observation quality when motion times out.
 * The request ends without renewing its deadline; explicit retry can reuse the
 * same instance and quality revision once public motion feedback has recovered. */
static void test_motion_timeout_keeps_visual_candidate_reusable(void)
{
    Fixture f;
    init(&f);
    f.config.motion_wait_us = 100000;
    assert(target_search_service_init(&f.service, &f.config, NULL, NULL) == 0);
    tick(&f, input(&f, 0, 0, 0));
    tick(&f, input(&f, 50, 0, 0));
    TargetResearchReport r;
    for (unsigned ms = 100; ms <= 300; ms += 50) {
        SensorSnapshot s = input(&f, ms, 0, 7);
        s.search.handoff_motion_ready = 0;
        r = tick(&f, s);
    }
    assert(r.state == TS_RESEARCH_EXHAUSTED && !r.motion.valid);
    assert(r.failure_reason == TS_FAILURE_MOTION_TIMEOUT);
    assert(!f.service.research.failed_cursor && r.candidate.id == 7);
    uint64_t original_request = r.request_id;
    r = tick(&f, input(&f, 350, 0, 7));
    assert(r.state == TS_RESEARCH_EXHAUSTED && r.request_id == original_request);
    assert(f.service.coordinator.output.state == TS_REQUEST_EXHAUSTED);
    assert(f.service.coordinator.output.failure_reason == TS_FAILURE_MOTION_TIMEOUT);
    for (unsigned ms = 400; ms <= 550; ms += 50) {
        SensorSnapshot s = input(&f, ms, 0, 7);
        s.search.navigation_request_id = 2;
        r = tick(&f, s);
    }
    assert(r.request_id != original_request && r.candidate.id == 7);
    assert(r.candidate.quality_revision == 1 && r.ready_to_execute);
}

/* Stored deadlines progress without fresh context, including an older context
 * version. Both pause-first and request-first expiry terminate consistently. */
static void test_stale_context_cannot_bypass_request_or_pause_expiry(void)
{
    for (unsigned variant = 0; variant < 4; ++variant) {
        Fixture f;
        init(&f);
        if (variant == 1) f.config.request_us = 200000;
        assert(target_search_service_init(&f.service, &f.config, NULL, NULL) == 0);
        tick(&f, input(&f, 0, 0, 0));
        tick(&f, input(&f, 50, 0, 0));
        SensorSnapshot s = input(&f, 100, 0, 0);
        s.search.timestamp_us = 1;
        tick(&f, s);
        uint64_t deadline = f.service.coordinator.pause_deadline_us;
        s = input(&f, variant == 1 ? 200 : 700, 0, 0);
        s.search.timestamp_us = 1;
        if (variant == 2) {
            s.search.epoch.target = 0;
            s.vision.epoch = s.search.epoch;
        } else if (variant == 3) {
            s.search.epoch.flight = 2;
            s.search.airborne = 0;
            s.search.takeoff_us = 0;
        }
        TargetResearchReport r = tick(&f, s);
        assert(s.timestamp_us >= deadline);
        assert(f.service.coordinator.output.state == TS_REQUEST_EXHAUSTED);
        assert(!f.service.coordinator.output.authorization.valid);
        assert(r.state == TS_RESEARCH_EXHAUSTED && !r.motion.valid);
        assert(r.failure_reason == (variant == 1 ? TS_FAILURE_REQUEST_TIMEOUT : TS_FAILURE_PAUSE_TIMEOUT));
        s = input(&f, 6000, 0, 0);
        s.search.timestamp_us = 1;
        r = tick(&f, s);
        assert(f.service.coordinator.output.state == TS_REQUEST_EXHAUSTED);
        assert(r.state == TS_RESEARCH_EXHAUSTED);
    }
}

/* A receiver rejection is control feedback, not failed visual association. It
 * may return to the source phase without demanding a new visual quality version. */
static void test_handoff_rejection_does_not_poison_visual_evidence(void)
{
    Fixture f;
    init(&f);
    TargetResearchReport r = prepare_handoff(&f);
    uint64_t phase_deadline = f.service.research.scan_deadline_us;
    SensorSnapshot s = input(&f, 250, 0, 7);
    accept(&s, &r);
    s.search.reply = TS_REPLY_REJECT;
    r = tick(&f, s);
    assert(f.service.coordinator.output.handoff.state == TS_HANDOFF_REJECTED);
    assert(!f.service.research.failed_cursor);
    assert(r.candidate.id == 7 && r.candidate.quality_revision == 1);
    assert(r.state == TS_RESEARCH_CONFIRM && f.service.research.scan_deadline_us == phase_deadline);
}

/* Exercise end-to-end protocol and motion requests without linking MSP or any
 * actual aircraft controller. Each test covers an externally visible contract. */
int main(void)
{
    test_initial_confirmation_and_commit();
    test_atomic_withdraw_and_improvement();
    test_motion_wait_and_old_reply();
    test_c_is_sticky();
    test_b_conversion_and_short_remainder();
    test_pause_resume_preserves_identity();
    test_one_lap_and_oscillation();
    test_execution_pairing();
    test_global_deadline_and_takeoff_identity();
    test_restored_original_preempts_candidate();
    test_uncertain_candidate_conversion();
    test_conversion_pending_and_denied();
    test_deadline_race_and_policy_boundaries();
    test_context_regression_does_not_restart_clock();
    test_conversion_waits_for_hold_before_acknowledging();
    test_motion_deadline_precedes_receiver_acceptance();
    test_motion_timeout_keeps_visual_candidate_reusable();
    test_stale_context_cannot_bypass_request_or_pause_expiry();
    test_handoff_rejection_does_not_poison_visual_evidence();
    puts("target research purposes, budgets, leases, coverage and atomic handoff PASS");
    return 0;
}
