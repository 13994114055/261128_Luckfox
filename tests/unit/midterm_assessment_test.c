#include "midterm_assessment.h"
#include "flight_runtime.h"
#include "target_search_fixture.h"
#include <math.h>
#include <stdio.h>

typedef struct {
    MidtermAssessment mode;
    SensorSnapshot snapshot;
    MissionStepOutput output;
    unsigned ms;
} Fixture;

/* Synthetic source/provider values exercise contracts only. The fixture does
 * not implement a real detector, state estimator, safety layer or flight send. */
static void initialize(Fixture *f, MidtermScene scene)
{
    memset(f, 0, sizeof(*f));
    MidtermAssessmentConfig config;
    assert(midterm_assessment_config_default(&config, scene, 1.5f) == 0);
    config.cleanup_reserve_us = 0;
    TargetSearchConfig sc = test_config();
    assert(midterm_assessment_init(&f->mode, &config, &sc, NULL, NULL) == 0);
    f->snapshot = test_snapshot(0, 0, 0);
    SensorSnapshot *s = &f->snapshot;
    s->search.airborne = s->search.departure_complete = 0;
    s->search.takeoff_us = 0;
    s->vision.source = TS_VISION_SOURCE_LIVE;
    s->vision.capture_yaw_valid = 1;
    s->search.sector.enabled = s->search.sector.valid = 1;
    s->search.sector.grant_id = s->search.sector.yaw_reference = 1;
    s->search.sector.center_deg = 170.0f;
    s->search.sector.left_deg = -30.0f;
    s->search.sector.right_deg = 30.0f;
    s->search.sector.boundary_margin_deg = 1.0f;
    s->search.sector.deadline_us = TEST_TIME(60000);
    s->flight.yaw_deg = 140.0f;
    s->assessment.start_id = 11;
    s->assessment.start_us = TEST_TIME(0);
    s->assessment.scene_reference = 99;
    s->assessment.preflight_ready = s->assessment.scene_ready = 1;
    s->assessment.candidate_set_ready = 1;
    s->assessment.pose_valid = s->assessment.heading_valid = s->assessment.stable = 1;
    s->assessment.power_allows_task = s->assessment.return_path_valid = 1;
    s->assessment.local_hold_valid = s->assessment.landing_area_valid = 1;
}

/* Refresh source clocks explicitly; preserve an old feedback timestamp unless
 * the test deliberately sends a new reply for the current immutable action. */
static void tick(Fixture *f, unsigned ms)
{
    f->ms = ms;
    SensorSnapshot *s = &f->snapshot;
    uint64_t now = TEST_TIME(ms);
    s->timestamp_us = s->search.timestamp_us = s->assessment.timestamp_us = now;
    s->camera.timestamp_us = s->flight.attitude_timestamp_us = s->flight.gyro_timestamp_us = now;
    s->vision.capture_us = now;
    s->vision.epoch = s->search.epoch;
    s->vision.capture_yaw_deg = s->flight.yaw_deg;
    s->vision.yaw_reference = s->search.yaw_reference;
    s->search.search_allowed = 1;
    assert(midterm_assessment_observe(&f->mode, s, now) == 0);
    MissionTask task = midterm_assessment_mission_task(&f->mode);
    assert(mission_task_step(&task, s, now, &f->output) == 0);
    assert(!f->output.control_valid && !f->output.control.valid);
}

/* Echo the pending operation rather than guessing its ID from stage numbers. */
static void reply(Fixture *f, unsigned ms)
{
    const MidtermActionRequest *a = &f->mode.report.action;
    assert(a->valid);
    MidtermActionFeedback *r = &f->snapshot.assessment.feedback;
    memset(r, 0, sizeof(*r));
    r->assessment_id = a->assessment_id;
    r->request_id = a->request_id;
    r->scene_reference = a->scene_reference;
    r->epoch = a->epoch;
    r->action = a->action;
    r->timestamp_us = TEST_TIME(ms);
    r->status = MA_FEEDBACK_COMPLETE;
    r->position_reached = r->height_reached = r->stable_duration_met = 1;
}

/* Public acknowledgement of search authority is a fixture action, not an
 * assignment performed by the strategy under test. */
static void grant(Fixture *f)
{
    const TargetSearchAuthorization *a = &f->mode.search.coordinator.output.authorization;
    assert(a->valid);
    f->snapshot.search.owner = TS_OWNER_SEARCH;
    f->snapshot.search.actual_request_id = a->request_id;
    f->snapshot.search.actual_lease_version = f->snapshot.search.hold_lease_version = a->lease_version;
}

/* Exercise the fixed-launch path with departure_complete deliberately false.
 * Completing navigation/alignment requires independent, current public facts. */
static void enter_preparation(Fixture *f)
{
    tick(f, 0);
    assert(f->output.assessment.action.action == MA_ACTION_PREFLIGHT);
    reply(f, 10); tick(f, 10);
    assert(f->mode.phase == MA_TAKEOFF);
    tick(f, 20);
    assert(f->output.assessment.action.action == MA_ACTION_TAKEOFF);
    f->snapshot.search.airborne = 1;
    f->snapshot.search.takeoff_us = TEST_TIME(30);
    reply(f, 30); tick(f, 30);
    tick(f, 40);
    assert(f->output.assessment.action.action == MA_ACTION_PREPARE);
}

/* Reach alignment through acknowledged takeoff/navigation rather than assigning
 * a phase directly, so the fixture retains real request and deadline history. */
static void enter_alignment(Fixture *f)
{
    enter_preparation(f);
    reply(f, 50); tick(f, 50);
    float expected_heading = ts_wrap_deg(f->snapshot.search.sector.center_deg +
                                         f->snapshot.search.sector.left_deg);
    f->snapshot.flight.yaw_deg = expected_heading;
    tick(f, 60);
    assert(f->output.assessment.action.action == MA_ACTION_ALIGN);
    assert(fabsf(f->output.assessment.action.heading_deg - expected_heading) < 0.001f);
}

/* Acknowledge actual alignment and search ownership through the public inputs. */
static void enter_search(Fixture *f)
{
    enter_alignment(f);
    reply(f, 70); tick(f, 70);
    assert(f->mode.phase == MA_SEARCH);
    grant(f); tick(f, 80);
    assert(f->output.search_motion.valid);
    assert(!f->snapshot.search.departure_complete);
}

/* Candidate confirmation uses three distinct source frames while braking. The
 * public receiver must subsequently echo this exact handoff proposal. */
static void confirm_target(Fixture *f)
{
    enter_search(f);
    TargetCandidate *v = &f->snapshot.vision.candidates[0];
    f->snapshot.vision.count = 1;
    v->id = 42; v->identity_trusted = 1; v->confidence = 0.9f; v->quality_revision = 1;
    tick(f, 90); tick(f, 140); tick(f, 190);
    const TargetResearchReport *r = &f->mode.search.research.report;
    assert(r->ready_to_execute && r->proposal_id);
}

/* Public acceptance is a separate event from visual/motion confirmation. */
static void enter_execution(Fixture *f)
{
    confirm_target(f);
    const TargetResearchReport *r = &f->mode.search.research.report;
    f->snapshot.search.reply = TS_REPLY_ACCEPT;
    f->snapshot.search.reply_epoch = r->epoch;
    f->snapshot.search.reply_request_id = r->request_id;
    f->snapshot.search.reply_proposal_id = r->proposal_id;
    tick(f, 200);
    assert(f->mode.phase == MA_EXECUTION);
    assert(!f->output.search_motion.valid);
}

/* End-to-end: current observation continues under COMMIT, split result/release
 * cannot start another search, and R arrival is separate from safe touchdown. */
static void test_nominal_lifecycle(void)
{
    Fixture f; initialize(&f, MA_SCENE_TWO); enter_execution(&f);
    assert(fabsf(f.mode.geometry.entry_elevation_deg + 62.5f) < 0.001f);
    f.snapshot.search.owner = TS_OWNER_EXECUTOR;
    f.snapshot.search.phase = TS_PHASE_COMMIT;
    f.snapshot.search.execution_id = 7;
    f.snapshot.search.execution_request_id = f.mode.execution_request_id;
    f.snapshot.search.execution_proposal_id = f.mode.execution_proposal_id;
    f.snapshot.search.execution_epoch = f.snapshot.search.epoch;
    f.snapshot.vision.count = 0;
    tick(&f, 210);
    assert(f.mode.phase == MA_EXECUTION && !f.output.search_motion.valid);
    assert(f.snapshot.target_observation.vision_available);
    f.snapshot.search.result_execution_id = 7;
    f.snapshot.search.executed_target_complete = 1;
    tick(&f, 250);
    assert(f.mode.phase == MA_EXECUTION);
    f.snapshot.search.returned_execution_id = 7;
    f.snapshot.search.owner = TS_OWNER_HOLD;
    f.snapshot.search.phase = TS_PHASE_PREPARE;
    tick(&f, 260); tick(&f, 270);
    assert(f.output.assessment.action.action == MA_ACTION_RELEASE);
    reply(&f, 280); tick(&f, 280); tick(&f, 290);
    assert(f.output.assessment.action.action == MA_ACTION_RETURN);
    assert(f.output.assessment.action.waypoint_m[0] == 0.0f);
    assert(f.output.assessment.action.waypoint_m[1] == 0.0f);
    assert(f.output.assessment.action.waypoint_m[2] == 1.5f);
    reply(&f, 300); f.snapshot.assessment.feedback.height_reached = 0; tick(&f, 300);
    assert(f.mode.phase == MA_RETURN);
    reply(&f, 310); tick(&f, 310); tick(&f, 320);
    assert(f.output.assessment.action.action == MA_ACTION_LAND_IN_PLACE);
    reply(&f, 330); f.snapshot.assessment.landed = 1; tick(&f, 330);
    assert(f.mode.phase == MA_LAND && f.output.request_landing);
    f.snapshot.assessment.disarmed = 1; f.snapshot.search.airborne = 0;
    tick(&f, 340);
    assert(f.mode.phase == MA_COMPLETE && !f.output.assessment.action.valid);
    assert(!f.output.assessment.public_finish_required);
}

/* A missing detector/source is unavailable observation, not a no-target image.
 * Test/replay data cannot accidentally unlock the physical handoff pathway. */
static void test_unavailable_vision(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE); enter_search(&f);
    uint64_t request = f.mode.search.coordinator.output.authorization.request_id;
    f.snapshot.vision.processing = TS_VISION_NONE;
    f.snapshot.vision.source = TS_VISION_SOURCE_UNSPECIFIED;
    tick(&f, 90);
    assert(f.output.assessment.vision_unavailable && !f.output.search_motion.valid);
    assert(!f.snapshot.target_observation.missing_count);
    assert(f.mode.search.coordinator.output.state == TS_REQUEST_PAUSED);
    assert(f.mode.search.coordinator.output.authorization.request_id == request);
    f.snapshot.vision.processing = TS_VISION_READY;
    f.snapshot.vision.source = TS_VISION_SOURCE_TEST;
    tick(&f, 100);
    assert(f.output.assessment.vision_unavailable);
    f.snapshot.vision.source = TS_VISION_SOURCE_REPLAY;
    tick(&f, 110);
    assert(f.output.assessment.vision_unavailable);
    tick(&f, 700);
    assert(f.output.assessment.scoring_closed && !f.output.assessment.ready_to_execute);
}

/* Expiry must run before same-tick feedback and before any new start event.
 * Cleanup persists beyond 60 seconds with independent, nonrenewing identity. */
static void test_exam_clock_and_feedback(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE);
    f.mode.config.preflight_us = 60000000;
    tick(&f, 0);
    uint64_t action = f.mode.report.action.request_id;
    reply(&f, 10); ++f.snapshot.assessment.feedback.request_id; tick(&f, 10);
    assert(f.mode.phase == MA_PREFLIGHT && f.mode.report.action.request_id == action);
    reply(&f, 60000);
    f.snapshot.assessment.start_id = 12;
    f.snapshot.assessment.start_us = TEST_TIME(60000);
    tick(&f, 60000);
    assert(f.output.assessment.scoring_closed && f.output.assessment.reason == MA_REASON_TIME);
    assert(f.output.assessment.assessment_id == 11);
    assert(f.output.assessment.deadline_us == TEST_TIME(60000));
    assert(f.mode.phase == MA_RELEASE);
    assert(f.output.assessment.action.deadline_us > TEST_TIME(60000));
    uint64_t cleanup_end = f.output.assessment.cleanup_deadline_us;
    tick(&f, 60100);
    assert(f.output.assessment.cleanup_deadline_us == cleanup_end);
    tick(&f, 85000);
    assert(f.mode.phase == MA_FAILED && f.output.assessment.public_finish_required);
}

/* Stale public data cannot keep a request alive forever or accept an arrival.
 * Safety takeover suppresses requests; recovery needs a new public token. */
static void test_safety_resume(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE); enter_search(&f);
    uint64_t deadline = f.mode.report.deadline_us;
    uint64_t request = f.mode.search.coordinator.output.authorization.request_id;
    f.snapshot.search.owner = TS_OWNER_SAFETY;
    f.snapshot.assessment.resume_version = 1;
    tick(&f, 100);
    assert(f.mode.phase == MA_SUSPENDED && !f.output.search_motion.valid);
    assert(!f.output.assessment.action.valid);
    f.snapshot.search.owner = TS_OWNER_HOLD;
    f.snapshot.assessment.recovery_complete = 1;
    tick(&f, 110);
    assert(f.mode.phase == MA_SUSPENDED);
    f.snapshot.assessment.resume_version = 2;
    tick(&f, 120);
    assert(f.mode.phase == MA_PREPARE);
    assert(f.mode.report.deadline_us == deadline);
    assert(f.mode.search.coordinator.output.authorization.request_id == request);
    assert(!f.mode.search.research.report.motion.valid);

    initialize(&f, MA_SCENE_ONE); enter_execution(&f);
    uint64_t execution_end = f.mode.phase_deadline_us;
    f.snapshot.search.owner = TS_OWNER_SAFETY;
    tick(&f, 250);
    f.snapshot.search.owner = TS_OWNER_HOLD;
    f.snapshot.assessment.recovery_complete = 1;
    f.snapshot.assessment.resume_version = 1;
    tick(&f, 270);
    assert(f.mode.phase == MA_EXECUTION);
    assert(f.mode.phase_deadline_us == execution_end);
}

/* Once return is invalid the strategy requests local landing through public
 * control. It cannot reuse a global position or assert an estimated arrival. */
static void test_return_fallback_and_references(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE); enter_search(&f);
    f.snapshot.assessment.finish_requested = 1;
    tick(&f, 100);
    reply(&f, 110); tick(&f, 110); tick(&f, 120);
    assert(f.mode.phase == MA_RETURN);
    f.snapshot.assessment.pose_valid = 0;
    tick(&f, 130); tick(&f, 140);
    assert(f.mode.phase == MA_LAND);
    assert(f.output.assessment.action.action == MA_ACTION_LAND_IN_PLACE);
    f.snapshot.assessment.landing_area_valid = 0;
    tick(&f, 150); tick(&f, 160);
    assert(f.mode.phase == MA_SAFE_FINISH);
    assert(f.output.assessment.action.action == MA_ACTION_SAFE_FINISH);
    f.snapshot.search.owner = TS_OWNER_SAFETY;
    tick(&f, 170);
    assert(!f.output.assessment.action.valid && !f.output.search_motion.valid);
}

/* Sector grants require explicit public expansion. Crossing +/-180 preserves
 * source heading bins and deadlines while changed references clear coverage. */
static void test_sector_expansion(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE); enter_search(&f);
    uint64_t request = f.mode.search.coordinator.output.authorization.request_id;
    uint64_t end = f.mode.search.coordinator.output.authorization.deadline_us;
    f.snapshot.flight.yaw_deg = 170.0f; tick(&f, 100);
    f.snapshot.flight.yaw_deg = -160.5f; tick(&f, 150);
    assert(f.mode.search.research.state == TS_RESEARCH_WAIT_TRANSITION);
    assert(f.mode.search.research.report.motion.yaw_rate_rad_s == 0.0f);
    tick(&f, 160);
    assert(f.mode.search.coordinator.output.authorization.purpose == TS_PURPOSE_A);
    TargetSearchSector *g = &f.snapshot.search.sector;
    g->grant_id = 2; g->purpose_c = 1; g->left_deg = -45.0f; g->right_deg = 45.0f;
    f.snapshot.search.permit_version = 2;
    tick(&f, 170); grant(&f); tick(&f, 180);
    assert(f.mode.search.coordinator.output.authorization.purpose == TS_PURPOSE_C);
    assert(f.mode.search.coordinator.output.authorization.request_id == request);
    assert(f.mode.search.coordinator.output.authorization.deadline_us == end);
    assert(f.mode.search.research.report.coverage_bins[90]);
    f.snapshot.flight.yaw_deg = -145.5f; tick(&f, 200);
    assert(f.mode.search.research.sector_right_reached);
    f.snapshot.flight.yaw_deg = 125.5f; tick(&f, 250);
    assert(f.output.assessment.scoring_closed);
    assert(!f.output.search_motion.valid);
}

/* A provider cannot mutate a lease's center or enable an unbounded scan by
 * dropping the sector flag. Capture headings are required in this mode. */
static void test_sector_invalidations(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE); enter_search(&f);
    f.snapshot.search.sector.center_deg += 1.0f;
    tick(&f, 100);
    assert(!f.output.search_motion.valid);
    assert(f.mode.search.coordinator.output.state == TS_REQUEST_PAUSED);
    initialize(&f, MA_SCENE_ONE); enter_search(&f);
    f.snapshot.vision.capture_yaw_valid = 0;
    tick(&f, 100);
    assert(f.output.assessment.vision_unavailable && !f.output.search_motion.valid);
    initialize(&f, MA_SCENE_ONE); enter_search(&f);
    f.snapshot.search.sector.enabled = 0;
    tick(&f, 100);
    assert(!f.output.search_motion.valid);
}

/* The selected task must not bypass the required public output arbiter, even
 * while waiting for feedback with no yaw request or direct ControlIntent. */
static int read_for_runtime(void *context, SensorSnapshot *s, uint64_t now)
{
    Fixture *f = context;
    *s = f->snapshot;
    s->timestamp_us = s->search.timestamp_us = s->assessment.timestamp_us = now;
    return 0;
}

/* Real transport is intentionally absent. Runtime rejection itself is the
 * observable contract and no hardware send function is installed. */
static void test_runtime_requires_resolver(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE); tick(&f, 0);
    FlightRuntime runtime;
    memset(&runtime, 0, sizeof(runtime));
    runtime.sensor_context = &f;
    runtime.read_snapshot = read_for_runtime;
    runtime.task = midterm_assessment_mission_task(&f.mode);
    assert(flight_runtime_set_policy(&runtime, &f.mode, NULL, midterm_assessment_observe, NULL) == 0);
    assert(flight_runtime_step(&runtime, TEST_TIME(0), &f.output) == -7);
}

/* An unregistered proposal from the old lease cannot be committed after a
 * regrant; expiry and invalid source data also beat the receiver's acceptance. */
static void test_handoff_boundaries(void)
{
    for (unsigned variant = 0; variant < 4; ++variant) {
        Fixture f; initialize(&f, MA_SCENE_ONE); confirm_target(&f);
        TargetResearchReport old = f.mode.search.research.report;
        f.snapshot.search.reply = TS_REPLY_ACCEPT;
        f.snapshot.search.reply_epoch = old.epoch;
        f.snapshot.search.reply_request_id = old.request_id;
        f.snapshot.search.reply_proposal_id = old.proposal_id;
        if (variant == 0) {
            f.snapshot.search.permit_version = 2;
            tick(&f, 200); grant(&f); tick(&f, 210);
        } else if (variant == 1) {
            f.mode.phase_deadline_us = TEST_TIME(200);
            tick(&f, 200);
        } else if (variant == 2) {
            f.snapshot.vision.source = TS_VISION_SOURCE_TEST;
            tick(&f, 200);
        } else {
            f.snapshot.assessment.candidate_set_ready = 0;
            tick(&f, 200);
        }
        assert(f.mode.phase != MA_EXECUTION);
        assert(f.snapshot.search_coordination.handoff.state != TS_HANDOFF_COMMITTED);
    }
}

/* A completed 90-degree initial scan cannot acquire the same range again by
 * relabelling it as C, nor can old source/flight references count as coverage. */
static void test_no_repeated_sector_and_stale_public(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE);
    f.mode.config.initial_half_span_deg = 45.0f;
    f.snapshot.search.sector.left_deg = -45.0f;
    f.snapshot.search.sector.right_deg = 45.0f;
    enter_search(&f);
    f.snapshot.flight.yaw_deg = -146.0f; tick(&f, 100);
    f.snapshot.search.sector.grant_id = 2;
    f.snapshot.search.sector.purpose_c = 1;
    f.snapshot.search.permit_version = 2;
    tick(&f, 130);
    assert(f.output.assessment.scoring_closed);

    initialize(&f, MA_SCENE_ONE); enter_search(&f);
    f.snapshot.assessment.timestamp_us = 1;
    f.snapshot.search.timestamp_us = 1;
    assert(midterm_assessment_observe(&f.mode, &f.snapshot, TEST_TIME(100)) == 0);
    assert(f.mode.phase == MA_SUSPENDED);
    assert(midterm_assessment_observe(&f.mode, &f.snapshot, TEST_TIME(6000)) == 0);
    assert(f.mode.report.scoring_closed);
    assert(!f.mode.search.research.report.motion.valid);
}

/* A previous execution may still be cached when a new handoff commits. Only
 * results linked to this handoff can complete it, regardless of their age/ID. */
static void test_execution_identity(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE); enter_execution(&f);
    f.snapshot.search.execution_id = 55;
    f.snapshot.search.execution_epoch = f.snapshot.search.epoch;
    f.snapshot.search.result_execution_id = f.snapshot.search.returned_execution_id = 55;
    f.snapshot.search.executed_target_complete = 1;
    f.snapshot.search.owner = TS_OWNER_HOLD;
    tick(&f, 210);
    assert(f.mode.phase == MA_EXECUTION);
    f.snapshot.search.execution_request_id = f.mode.execution_request_id;
    f.snapshot.search.execution_proposal_id = f.mode.execution_proposal_id + 1;
    tick(&f, 220);
    assert(f.mode.phase == MA_EXECUTION);
    f.snapshot.search.execution_proposal_id = f.mode.execution_proposal_id;
    tick(&f, 230);
    assert(f.output.assessment.scoring_closed);
}

/* Out-of-sector feedback is a public recovery/alignment condition. The search
 * task must not attempt to fix it by issuing an ordinary yaw request itself. */
static void test_actual_boundary_and_start_conditions(void)
{
    Fixture f; initialize(&f, MA_SCENE_ONE); enter_search(&f);
    f.snapshot.flight.yaw_deg = -159.0f;
    tick(&f, 100);
    assert(!f.output.search_motion.valid);
    assert(f.snapshot.search_coordination.state == TS_REQUEST_PAUSED);
    initialize(&f, MA_SCENE_ONE);
    f.snapshot.search.airborne = 1;
    f.snapshot.search.takeoff_us = TEST_TIME(0);
    tick(&f, 0);
    assert(f.output.assessment.scoring_closed);
    assert(f.output.assessment.action.action != MA_ACTION_TAKEOFF);
}

/* Reach each cleanup phase with current public feedback and keep the pending
 * request available for interruption, timeout and landing-target scenarios. */
static void enter_cleanup(Fixture *f, MidtermPhase phase)
{
    enter_search(f);
    f->snapshot.assessment.finish_requested = 1;
    tick(f, 100);
    if (phase == MA_RELEASE) return;
    reply(f, 110); tick(f, 110); tick(f, 120);
    assert(f->mode.phase == MA_RETURN && f->output.assessment.action.valid);
    if (phase == MA_RETURN) return;
    reply(f, 130); tick(f, 130); tick(f, 140);
    assert(f->mode.phase == MA_LAND && f->output.assessment.action.valid);
    if (phase == MA_LAND) return;
    f->snapshot.assessment.landing_area_valid = 0;
    tick(f, 150); tick(f, 160);
    assert(phase == MA_SAFE_FINISH && f->mode.phase == MA_SAFE_FINISH);
}

/* Safety interruption revokes the cleanup request itself. Healthy ownership,
 * old completion feedback or a token issued during takeover cannot resume it. */
static void test_cleanup_reauthorization(void)
{
    const MidtermPhase phases[] = {MA_RELEASE, MA_RETURN, MA_LAND, MA_SAFE_FINISH};
    for (unsigned i = 0; i < sizeof(phases) / sizeof(phases[0]); ++i) {
        Fixture f; initialize(&f, MA_SCENE_ONE); enter_cleanup(&f, phases[i]);
        MidtermActionRequest old = f.output.assessment.action;
        uint64_t cleanup_end = f.mode.report.cleanup_deadline_us;
        unsigned start = f.ms;
        reply(&f, start + 10);
        f.snapshot.search.owner = TS_OWNER_SAFETY;
        f.snapshot.assessment.resume_version = 1;
        tick(&f, start + 10);
        assert(!f.output.assessment.action.valid);
        assert(f.output.assessment.cancelled_action_id == old.request_id);
        f.snapshot.search.owner = TS_OWNER_HOLD;
        tick(&f, start + 20);
        assert(f.mode.phase == phases[i] && !f.output.assessment.action.valid);
        assert(!f.mode.report.action.valid);
        f.snapshot.assessment.recovery_complete = 1;
        tick(&f, start + 30);
        assert(!f.output.assessment.action.valid);
        f.snapshot.search.owner = TS_OWNER_SAFETY;
        f.snapshot.assessment.resume_version = 2;
        tick(&f, start + 40);
        f.snapshot.search.owner = TS_OWNER_HOLD;
        tick(&f, start + 50);
        assert(!f.output.assessment.action.valid);
        f.snapshot.assessment.resume_version = 3;
        tick(&f, start + 60);
        assert(f.mode.phase == phases[i] && f.output.assessment.action.valid);
        assert(f.output.assessment.action.request_id != old.request_id);
        assert(f.output.assessment.action.deadline_us == old.deadline_us);
        assert(f.mode.report.cleanup_deadline_us == cleanup_end);
    }

    Fixture f; initialize(&f, MA_SCENE_ONE); enter_cleanup(&f, MA_RETURN);
    uint64_t cleanup_end = f.mode.report.cleanup_deadline_us;
    unsigned return_end = (unsigned)((f.mode.phase_deadline_us - TEST_TIME(0)) / 1000);
    f.snapshot.search.owner = TS_OWNER_SAFETY;
    tick(&f, 130);
    f.snapshot.search.owner = TS_OWNER_HOLD;
    tick(&f, return_end);
    assert(f.mode.phase == MA_LAND && !f.output.assessment.action.valid);
    assert(f.mode.report.cleanup_deadline_us == cleanup_end);
    tick(&f, (unsigned)((cleanup_end - TEST_TIME(0)) / 1000));
    assert(f.mode.phase == MA_FAILED && !f.output.assessment.action.valid);
    assert(f.output.assessment.public_finish_required);
}

/* Preparation/alignment prerequisites must win over a same-tick old completion.
 * Restoring them creates a new request within the original phase deadline. */
static void test_action_prerequisite_revocation(void)
{
    for (unsigned stage = 0; stage < 2; ++stage) {
        for (unsigned condition = 0; condition < (stage ? 5u : 4u); ++condition) {
            Fixture f; initialize(&f, MA_SCENE_ONE);
            if (stage) enter_alignment(&f); else enter_preparation(&f);
            MidtermPhase phase = f.mode.phase;
            MidtermActionRequest old = f.output.assessment.action;
            unsigned start = f.ms;
            reply(&f, start + 10);
            if (condition == 0) f.snapshot.assessment.pose_valid = 0;
            if (condition == 1) f.snapshot.assessment.heading_valid = 0;
            if (condition == 2) f.snapshot.assessment.scene_ready = 0;
            if (condition == 3) ++f.snapshot.assessment.scene_reference;
            if (condition == 4) f.snapshot.search.sector.valid = 0;
            tick(&f, start + 10);
            assert(f.mode.phase == phase && !f.output.assessment.action.valid);
            assert(f.output.assessment.cancelled_action_id == old.request_id);
            assert(!f.mode.report.action.valid);
            assert(f.mode.phase_deadline_us == old.deadline_us);
            f.snapshot.assessment.pose_valid = f.snapshot.assessment.heading_valid = 1;
            f.snapshot.assessment.scene_ready = f.snapshot.search.sector.valid = 1;
            f.snapshot.assessment.scene_reference = old.scene_reference;
            tick(&f, start + 20);
            assert(f.mode.phase == phase && f.output.assessment.action.valid);
            assert(f.output.assessment.action.request_id != old.request_id);
            assert(f.output.assessment.action.deadline_us == old.deadline_us);
        }
    }
}

/* A newer grant/permit replaces the pending alignment once; an unauthorized
 * mutation stays revoked. Neither path may extend the original align budget. */
static void test_alignment_grant_replacement(void)
{
    for (unsigned variant = 0; variant < 5; ++variant) {
        Fixture f; initialize(&f, MA_SCENE_ONE); enter_alignment(&f);
        MidtermActionRequest old = f.output.assessment.action;
        reply(&f, 70);
        if (variant != 4) f.snapshot.search.sector.center_deg += 10.0f;
        if (variant == 3) {
            ++f.snapshot.search.yaw_reference;
            f.snapshot.search.sector.yaw_reference = f.snapshot.search.yaw_reference;
        }
        if (variant != 1 && variant != 4) ++f.snapshot.search.sector.grant_id;
        if (variant != 2) ++f.snapshot.search.permit_version;
        tick(&f, 70);
        assert(f.mode.phase == MA_ALIGN);
        assert(f.output.assessment.cancelled_action_id == old.request_id);
        if (variant == 1 || variant == 2) {
            assert(!f.output.assessment.action.valid);
            assert(f.mode.phase_deadline_us == old.deadline_us);
            tick(&f, (unsigned)((old.deadline_us - TEST_TIME(0)) / 1000));
            assert(f.output.assessment.scoring_closed);
            assert(f.output.assessment.action.action != MA_ACTION_ALIGN);
            continue;
        }
        assert(f.output.assessment.action.valid);
        assert(f.output.assessment.action.request_id != old.request_id);
        assert(f.output.assessment.action.sector_grant_id == f.snapshot.search.sector.grant_id);
        float heading = variant == 4 ? 140.0f : 150.0f;
        assert(f.output.assessment.action.heading_deg == heading);
        assert(f.output.assessment.action.deadline_us == old.deadline_us);
        uint64_t replacement = f.output.assessment.action.request_id;
        tick(&f, 80);
        assert(f.mode.phase == MA_ALIGN && f.output.assessment.action.request_id == replacement);
        f.snapshot.flight.yaw_deg = heading;
        reply(&f, 90); tick(&f, 90);
        assert(f.mode.phase == MA_SEARCH);
    }
}

/* Hangar support is a capability, not proof of home arrival. Failed return
 * paths request local landing; verified home arrival retains hangar semantics. */
static void test_hangar_return_fallback(void)
{
    for (unsigned variant = 0; variant < 8; ++variant) {
        Fixture f; initialize(&f, MA_SCENE_ONE);
        f.mode.config.hangar_enabled = 1;
        enter_cleanup(&f, variant == 0 ? MA_RELEASE : MA_RETURN);
        unsigned now = f.ms + 10;
        if (variant == 0) {
            f.snapshot.assessment.return_path_valid = 0;
            reply(&f, now);
        } else if (variant == 1) f.snapshot.assessment.pose_valid = 0;
        else if (variant == 2) {
            reply(&f, now);
            f.snapshot.assessment.feedback.status = MA_FEEDBACK_FAILED;
        } else if (variant == 3) {
            now = (unsigned)((f.mode.phase_deadline_us - TEST_TIME(0)) / 1000);
        } else if (variant == 5) f.snapshot.assessment.return_path_valid = 0;
        else if (variant == 6) ++f.snapshot.assessment.scene_reference;
        else if (variant == 7) {
            f.snapshot.assessment.return_path_valid = 0;
            f.snapshot.assessment.landing_area_valid = 0;
        } else reply(&f, now);
        tick(&f, now); tick(&f, now + 1);
        if (variant == 7) {
            assert(f.mode.phase == MA_SAFE_FINISH);
            assert(f.output.assessment.action.action == MA_ACTION_SAFE_FINISH);
            continue;
        }
        assert(f.mode.phase == MA_LAND);
        MidtermAction expected = variant == 4 ? MA_ACTION_LAND_HANGAR : MA_ACTION_LAND_IN_PLACE;
        assert(f.output.assessment.action.action == expected);
        reply(&f, now + 2);
        f.snapshot.assessment.landed = f.snapshot.assessment.disarmed = 1;
        tick(&f, now + 2);
        if (variant == 4) {
            assert(f.mode.phase == MA_LAND);
            f.snapshot.assessment.hangar_landed = 1;
            tick(&f, now + 3);
        }
        assert(f.mode.phase == MA_COMPLETE);
    }
}

/* Invoke independent behavioral scenarios, retaining the existing shared search
 * tests as regression checks rather than duplicating their implementation. */
int main(int argc, char **argv)
{
    if (argc == 2) {
        if (!strcmp(argv[1], "cleanup_reauthorization")) test_cleanup_reauthorization();
        else if (!strcmp(argv[1], "action_prerequisites")) test_action_prerequisite_revocation();
        else if (!strcmp(argv[1], "alignment_grant")) test_alignment_grant_replacement();
        else if (!strcmp(argv[1], "hangar_fallback")) test_hangar_return_fallback();
        else return 2;
        puts("selected midterm regression PASS");
        return 0;
    }
    test_nominal_lifecycle();
    test_unavailable_vision();
    test_exam_clock_and_feedback();
    test_safety_resume();
    test_return_fallback_and_references();
    test_sector_expansion();
    test_sector_invalidations();
    test_runtime_requires_resolver();
    test_handoff_boundaries();
    test_no_repeated_sector_and_stale_public();
    test_execution_identity();
    test_actual_boundary_and_start_conditions();
    test_cleanup_reauthorization();
    test_action_prerequisite_revocation();
    test_alignment_grant_replacement();
    test_hangar_return_fallback();
    puts("midterm single-aircraft lifecycle, sector grants, deadlines, vision and cleanup PASS");
    return 0;
}
