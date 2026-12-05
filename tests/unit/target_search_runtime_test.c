#include "target_search_service.h"
#include "flight_runtime.h"
#include "target_search_fixture.h"
#include <stdio.h>

typedef struct {
    TargetSearchService service;
    SensorSnapshot next;
    int reads, contexts, observations, resolves, sends;
    int fail_context, fail_observe, fail_resolve, suppress, public_override;
    float sent_rate;
} Fixture;

/* Hardware capture does not publish mission authority or own visual inference. */
static int read_snapshot(void *context, SensorSnapshot *s, uint64_t now)
{
    Fixture *f = context;
    assert(now == f->next.timestamp_us);
    ++f->reads;
    *s = f->next;
    memset(&s->search, 0, sizeof(s->search));
    memset(&s->vision, 0, sizeof(s->vision));
    return 0;
}

/* Shared provider attaches coherent public context and source-timestamped YOLO
 * output. Ordinary unavailable inference is a status, not a callback error. */
static int update_context(void *context, SensorSnapshot *s, uint64_t now)
{
    Fixture *f = context;
    ++f->contexts;
    assert(s->timestamp_us == now);
    if (f->fail_context) return -1;
    s->search = f->next.search;
    s->vision = f->next.vision;
    return 0;
}

/* Resident monitoring is independent of whether a navigation/search/executor
 * callback has been installed or is selected in the common runtime. */
static int observe(void *context, SensorSnapshot *s, uint64_t now)
{
    Fixture *f = context;
    ++f->observations;
    if (f->fail_observe) return -1;
    return target_search_service_observe(&f->service, s, now);
}

/* Mock final safety/control authority, proving clamp, override and suppression
 * ordering only. It emits no real RC/MSP data and is not a flight controller. */
static int resolve(void *context, const SensorSnapshot *s, const MissionStepOutput *requested,
                     uint64_t now, ControlIntent *out)
{
    Fixture *f = context;
    ++f->resolves;
    assert(ts_epoch_equal(s->target_observation.epoch, s->search.epoch));
    if (f->fail_resolve) return -1;
    if (f->suppress) return 0;
    if (f->public_override) {
        out->valid = 1;
        out->timestamp_us = now;
        out->yaw_rate_rad_s = 0.125f;
        return 0;
    }
    if (requested->search_motion.valid) {
        const TargetSearchAuthorization *a = &s->search_coordination.authorization;
        assert(a->valid && s->search.owner == TS_OWNER_SEARCH);
        assert(ts_epoch_equal(requested->search_motion.epoch, s->search.epoch));
        assert(requested->search_motion.request_id == a->request_id);
        assert(requested->search_motion.lease_version == a->lease_version);
        out->valid = 1;
        out->timestamp_us = now;
        out->yaw_rate_rad_s = requested->search_motion.yaw_rate_rad_s;
        if (out->yaw_rate_rad_s > 0.05f) out->yaw_rate_rad_s = 0.05f;
    }
    return 0;
}

/* Record only the resolved synthetic intent, never a physical device send. */
static int send_control(void *context, const ControlIntent *out)
{
    Fixture *f = context;
    assert(out->valid);
    ++f->sends;
    f->sent_rate = out->yaw_rate_rad_s;
    return 0;
}

/* Model a different selected task. Shared arbitration must still override it,
 * and its invocation must have followed the resident monitor. */
static int executor(void *context, const SensorSnapshot *s, uint64_t now,
                      MissionStepOutput *out)
{
    (void)context;
    assert(s->target_observation.vision_available);
    out->state = MISSION_STATE_RUNNING;
    out->control_valid = out->control.valid = 1;
    out->control.timestamp_us = now;
    out->control.yaw_rate_rad_s = 9.0f;
    return 0;
}

/* Mimic public acknowledgement of the last grant using one coherent snapshot. */
static void next_snapshot(Fixture *f, unsigned ms)
{
    f->next = test_snapshot(ms, 0, 0);
    const TargetSearchAuthorization *a = &f->service.coordinator.output.authorization;
    if (a->valid) {
        f->next.search.owner = TS_OWNER_SEARCH;
        f->next.search.actual_request_id = a->request_id;
        f->next.search.actual_lease_version = f->next.search.hold_lease_version = a->lease_version;
    }
}

/* Verify boot observation without a task, shared search integration, all failure
 * suppression paths and observation while another task owns COMMIT. */
int main(void)
{
    Fixture f;
    memset(&f, 0, sizeof(f));
    TargetSearchConfig config = test_config();
    assert(target_search_service_init(&f.service, &config, NULL, NULL) == 0);
    FlightRuntime runtime;
    memset(&runtime, 0, sizeof(runtime));
    runtime.sensor_context = runtime.control_context = &f;
    runtime.read_snapshot = read_snapshot;
    runtime.send_control = send_control;
    assert(flight_runtime_set_policy(&runtime, &f, update_context, observe, NULL) == 0);
    MissionStepOutput out;
    next_snapshot(&f, 0);
    f.next.search.airborne = 0;
    assert(flight_runtime_step(&runtime, TEST_TIME(0), &out) == 0);
    assert(f.observations == 1 && !f.sends && out.state == MISSION_STATE_IDLE);
    runtime.task = target_research_mission_task(&f.service.research);
    next_snapshot(&f, 50);
    assert(flight_runtime_step(&runtime, TEST_TIME(50), &out) == 0);
    next_snapshot(&f, 100);
    assert(flight_runtime_step(&runtime, TEST_TIME(100), &out) == -7);
    assert(out.search_motion.valid && !f.sends);
    flight_runtime_set_policy(&runtime, &f, update_context, observe, resolve);
    next_snapshot(&f, 150);
    assert(flight_runtime_step(&runtime, TEST_TIME(150), &out) == 0);
    assert(f.sends == 1 && f.sent_rate <= 0.05f);
    f.suppress = 1;
    next_snapshot(&f, 200);
    assert(flight_runtime_step(&runtime, TEST_TIME(200), &out) == 0 && f.sends == 1);
    f.suppress = 0;
    f.fail_resolve = 1;
    next_snapshot(&f, 250);
    assert(flight_runtime_step(&runtime, TEST_TIME(250), &out) == -7 && f.sends == 1);
    f.fail_resolve = 0;
    f.fail_context = 1;
    int observations = f.observations, resolves = f.resolves;
    next_snapshot(&f, 300);
    assert(flight_runtime_step(&runtime, TEST_TIME(300), &out) == -6);
    assert(f.observations == observations && f.resolves == resolves && f.sends == 1);
    f.fail_context = 0;
    f.fail_observe = 1;
    next_snapshot(&f, 350);
    assert(flight_runtime_step(&runtime, TEST_TIME(350), &out) == -8);
    assert(f.resolves == resolves && f.sends == 1);
    f.fail_observe = 0;
    runtime.task.name = "executor";
    runtime.task.context = &f;
    runtime.task.step = executor;
    f.public_override = 1;
    next_snapshot(&f, 400);
    f.next.search.owner = TS_OWNER_EXECUTOR;
    f.next.search.phase = TS_PHASE_COMMIT;
    assert(flight_runtime_step(&runtime, TEST_TIME(400), &out) == 0);
    assert(f.sends == 2 && f.sent_rate == 0.125f);
    assert(!f.service.research.report.motion.valid);
    puts("boot/resident search observation, policy ordering and no-fallback output PASS");
    return 0;
}
