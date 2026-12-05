#ifndef TARGET_SEARCH_TEST_FIXTURE_H
#define TARGET_SEARCH_TEST_FIXTURE_H
#include "target_search_common.h"
#include <assert.h>
#include <string.h>
#define TEST_TIME(ms) (1000000ULL + (uint64_t)(ms) * 1000ULL)

/* Synthetic values make deadlines visible in short host scenarios. They are
 * not airframe tuning and must not be copied into a real flight configuration. */
static TargetSearchConfig test_config(void)
{
    TargetSearchConfig c;
    memset(&c, 0, sizeof(c));
    c.flight_budget_us = TARGET_SEARCH_FLIGHT_BUDGET_US;
    c.context_age_us = c.camera_age_us = c.vision_age_us = 200000;
    c.flight_state_age_us = 200000;
    c.max_evidence_gap_us = 150000;
    c.loss_span_us = c.reconfirm_span_us = 100000;
    c.loss_samples = c.confirm_samples = 3;
    c.memory_us = 600000;
    c.request_us = 5000000;
    c.admission_us = c.motion_wait_us = 500000;
    c.pause_us = 600000;
    c.short_window_us = 200000;
    c.local_us = 500000;
    c.scan_us = 2000000;
    c.candidate_us = 400000;
    c.candidate_recheck_us = 100000;
    c.handoff_us = 300000;
    c.transition_wait_us = 250000;
    c.max_tick_us = 100000;
    c.min_confidence = 0.7f;
    c.scan_rate_rad_s = 0.8f;
    c.local_rate_rad_s = 0.3f;
    c.yaw_accel_rad_s2 = 2.0f;
    c.local_half_span_deg = 20.0f;
    c.ready_yaw_rate_rad_s = 0.03f;
    return c;
}

/* Simulate shared owners and a single associated visual candidate. Hardware
 * remains absent; each source has an explicit capture/freshness timestamp. */
static SensorSnapshot test_snapshot(unsigned ms, uint64_t original, uint64_t seen)
{
    SensorSnapshot s;
    memset(&s, 0, sizeof(s));
    uint64_t now = TEST_TIME(ms);
    s.timestamp_us = now;
    s.camera.timestamp_us = now;
    s.camera.valid = 1;
    s.flight.timestamp_us = now;
    s.flight.attitude_timestamp_us = s.flight.gyro_timestamp_us = now;
    s.flight.attitude_valid = s.flight.gyro_valid = 1;
    s.search.epoch.flight = s.search.epoch.mission = s.search.epoch.target = 1;
    s.search.navigation_epoch = s.search.epoch;
    s.search.timestamp_us = now;
    s.search.takeoff_us = TEST_TIME(0);
    s.search.original_id = original;
    s.search.airborne = s.search.departure_complete = s.search.monitor_enabled = 1;
    s.search.search_allowed = s.search.healthy = 1;
    s.search.hold_ready = s.search.handoff_motion_ready = 1;
    s.search.permit_version = s.search.yaw_reference = 1;
    s.search.owner = TS_OWNER_HOLD;
    s.search.return_owner = TS_OWNER_NAVIGATION;
    s.search.phase = TS_PHASE_SEARCH;
    s.search.navigation_request_id = 1;
    s.search.reselect_policy = TS_POLICY_ALLOW;
    s.vision.processing = TS_VISION_READY;
    s.vision.epoch = s.search.epoch;
    s.vision.capture_us = now;
    s.vision.original_relation = seen && seen == original ? TS_MATCH_ORIGINAL :
                                 seen ? TS_MATCH_OTHER : TS_MATCH_NONE;
    if (seen) {
        s.vision.count = 1;
        s.vision.candidates[0].id = seen;
        s.vision.candidates[0].identity_trusted = 1;
        s.vision.candidates[0].confidence = 0.9f;
        s.vision.candidates[0].quality_revision = 1;
        s.vision.candidates[0].target_type = 1;
    }
    return s;
}
#endif
