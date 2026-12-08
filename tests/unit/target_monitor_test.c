#include "target_monitor.h"
#include "target_search_fixture.h"
#include <stdio.h>

/* Drive the monitor through exactly the same source snapshot contract as tasks. */
static TargetMonitorReport tick(TargetMonitor *m, SensorSnapshot s)
{
    TargetMonitorReport r;
    assert(target_monitor_step(m, &s, s.timestamp_us, &r) == 0);
    return r;
}

/* Boot/first search must not invent a lost original target. Formal loss needs
 * both distinct images and source-time span, with one latched event per episode. */
static void test_evidence_and_event_identity(void)
{
    TargetSearchConfig c = test_config();
    TargetMonitor m;
    assert(target_monitor_init(&m, &c) == 0);
    SensorSnapshot s = test_snapshot(0, 42, 0);
    s.search.airborne = 0;
    assert(tick(&m, s).missing_count == 0);
    s = test_snapshot(50, 42, 0);
    TargetMonitorReport r = tick(&m, s);
    assert(r.missing_count == 1 && r.demand_active && !r.loss_latched);
    uint64_t demand = r.demand_id;
    s = test_snapshot(100, 42, 99);
    r = tick(&m, s);
    assert(r.demand_id == demand && r.demand_reason == TS_MATCH_OTHER);
    s = test_snapshot(125, 42, 0);
    s.vision.capture_us = TEST_TIME(100);
    assert(tick(&m, s).missing_count == 2);
    s = test_snapshot(150, 42, 0);
    s.vision.original_relation = TS_MATCH_UNCERTAIN;
    r = tick(&m, s);
    assert(r.loss_latched && r.missing_count == 3 && r.demand_id == demand);
    uint64_t loss = r.loss_event_id;
    r = tick(&m, test_snapshot(200, 42, 0));
    assert(r.loss_event_id == loss && r.loss_latched);
    s = test_snapshot(225, 42, 42);
    s.search.epoch.target = 0;
    s.vision.epoch = s.search.epoch;
    r = tick(&m, s);
    assert(r.loss_latched && r.loss_event_id == loss);
    assert(r.epoch.target == 1 && !r.vision_available);
    s = test_snapshot(250, 42, 42);
    s.search.owner = TS_OWNER_EXECUTOR;
    s.search.phase = TS_PHASE_COMMIT;
    r = tick(&m, s);
    assert(r.loss_latched && r.reconfirm_count == 1);
    tick(&m, test_snapshot(300, 42, 42));
    r = tick(&m, test_snapshot(350, 42, 42));
    assert(!r.loss_latched && r.restored_loss_id == loss && r.restored_event_id);
    uint64_t restored = r.restored_event_id;
    assert(tick(&m, test_snapshot(400, 42, 42)).restored_event_id == restored);
}

/* Vision errors break fragments but retain loss. A cached pre-error result
 * cannot heal the outage, and interrupted time cannot satisfy missing span. */
static void test_outage_and_versions(void)
{
    TargetSearchConfig c = test_config();
    TargetMonitor m;
    assert(target_monitor_init(&m, &c) == 0);
    tick(&m, test_snapshot(0, 42, 42));
    tick(&m, test_snapshot(50, 42, 0));
    SensorSnapshot s = test_snapshot(100, 42, 0);
    s.vision.processing = TS_VISION_ERROR;
    TargetMonitorReport r = tick(&m, s);
    assert(!r.vision_available && !r.missing_count && r.memory_valid);
    s = test_snapshot(120, 42, 0);
    s.vision.processing = TS_VISION_PENDING;
    assert(!tick(&m, s).vision_available);
    r = tick(&m, test_snapshot(150, 42, 0));
    assert(r.missing_count == 1 && r.missing_first_us == TEST_TIME(150));
    tick(&m, test_snapshot(200, 42, 0));
    r = tick(&m, test_snapshot(250, 42, 0));
    assert(r.loss_latched);
    s = test_snapshot(300, 42, 0);
    s.camera.valid = 0;
    assert(tick(&m, s).loss_latched);
    s = test_snapshot(350, 42, 42);
    ++s.search.epoch.target;
    s.vision.epoch = s.search.epoch;
    r = tick(&m, s);
    assert(!r.loss_latched && !r.demand_id && r.status == TS_OBS_VISIBLE);
    s = test_snapshot(1000, 0, 0);
    ++s.search.epoch.target;
    s.vision.epoch = s.search.epoch;
    r = tick(&m, s);
    assert(!r.memory_valid && !r.loss_latched);
    s = test_snapshot(1050, 42, 0);
    ++s.search.epoch.target;
    /* The old association version cannot become evidence for the new target. */
    r = tick(&m, s);
    assert(!r.vision_available && !r.missing_count);
}

/* Only facts and event semantics are tested; no flight-control API is linked. */
int main(void)
{
    test_evidence_and_event_identity();
    test_outage_and_versions();
    puts("resident target monitor evidence, outage, versions and event identity PASS");
    return 0;
}
