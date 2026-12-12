#include "takeoff_hover_mission.h"
#include "first_stage_program.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static SensorSnapshot observation;
static uint16_t sent[16];
static int send_count, channels_sent, snapshot_error, transport_error, snapshot_count;
static uint64_t frozen_stamp;
static uint64_t frozen_imu_stamp;
static uint8_t fc_arm_valid, fc_armed;
static uint64_t fc_arm_stamp, completion_delta;
static uint64_t source_delta, completion_override;

int sensor_manager_snapshot(SensorManager *manager, SensorSnapshot *s,
                            uint64_t now)
{
    (void)manager;
    ++snapshot_count;
    *s = observation;
    s->timestamp_us = now;
    s->flight.attitude_timestamp_us = now + source_delta;
    s->flight.gyro_timestamp_us = now + source_delta;
    if (s->flight.accel_valid) s->flight.accel_timestamp_us = now + source_delta;
    if (frozen_imu_stamp) {
        s->flight.attitude_timestamp_us = frozen_imu_stamp;
        s->flight.gyro_timestamp_us = frozen_imu_stamp;
        s->flight.accel_timestamp_us = frozen_imu_stamp;
    }
    s->completed_timestamp_us = completion_delta ? now + completion_delta : 0;
    if (completion_override) s->completed_timestamp_us = completion_override;
    s->flight.arm_status_timestamp_us = fc_arm_stamp ? fc_arm_stamp :
        now + completion_delta;
    s->flight.arm_status_valid = fc_arm_valid;
    s->flight.armed = fc_armed;
    s->flow.timestamp_us = frozen_stamp ? frozen_stamp : now + source_delta;
    s->flow.range_timestamp_us = frozen_stamp ? frozen_stamp : now + source_delta;
    return snapshot_error;
}

int sensor_manager_reopen_flow_serial(SensorManager *manager)
{
    (void)manager;
    return 0;
}

int msp_client_send_rc(msp_client_t *client, const uint16_t *rc, int count)
{
    (void)client;
    memcpy(sent, rc, (size_t)count * sizeof(*rc));
    channels_sent = count;
    ++send_count;
    return transport_error ? -1 : count;
}

typedef struct {
    SensorManager sensors;
    msp_client_t msp;
    PositionHoldTask hold;
    FlightApp app;
    TakeoffHoverMission mission;
    uint64_t now;
} Fixture;

static const TakeoffHoverConfig config = {
    .calibrated_hover_rc = 1500, /* All values here are synthetic, NOT tuning. */
    .target_height_m = 0.2f, .height_tolerance_m = 0.015f,
    .vertical_speed_tolerance_m_s = 0.08f,
    .position_tolerance_m = 0.03f, .horizontal_speed_tolerance_m_s = 0.05f,
    .stable_confirm_us = 100000, .hover_duration_us = 200000,
    .takeoff_timeout_us = 3000000,
    .max_observation_gap_us = 40000,
};

static void setup(Fixture *f)
{
    *f = (Fixture){.now = 1000000};
    f->sensors.arm_feedback_enabled = 1;
    observation = (SensorSnapshot){
        .flow = {.distance_mm = 100, .range_valid = 1, .flow_valid = 1,
                 .flow_quality = 120, .range_quality = 255, .flow_delta_us = 20000},
        .flight = {.attitude_valid = 1, .gyro_valid = 1},
    };
    snapshot_error = transport_error = 0;
    frozen_stamp = 0;
    frozen_imu_stamp = 0;
    fc_arm_stamp = completion_delta = 0;
    source_delta = completion_override = 0;
    fc_arm_valid = fc_armed = 1;
    send_count = snapshot_count = 0;
    position_hold_task_init(&f->hold);
    assert(position_hold_controller_set_takeoff_reference(&f->hold.controller,
                                                          0.03f) == 0);
    MissionTask task = position_hold_task_bind(&f->hold);
    const MspControlOutputConfig mapping = {
        .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE,
        .angle_limit_rad = {0.5f, 0.5f},
        .rc_min_us = 1000, .rc_mid_us = 1500, .rc_max_us = 2000,
        .rate_limit_rad_s = {4, 4, 4}, .include_throttle = 1,
        .thrust_min_n = 0, .thrust_max_n = 2.8f,
        .throttle_min_us = 1000, .throttle_max_us = 2000,
        .include_arm_aux1 = 1, .aux1_armed_us = 1000, .aux1_disarmed_us = 2000,
    };
    assert(flight_app_init(&f->app, &f->sensors, &f->msp, &task, &mapping) == 0);
    const FlightArmConfig arm = {
        .arm_hold_us = 20000, .throttle_low_us = 1000,
        .aux1_armed_us = 1000, .aux1_disarmed_us = 2000,
    };
    assert(flight_app_enable_arm(&f->app, &arm) == 0);
    const FlightArmInput input = {
        .sensors_ok = 1, .msp_ok = 1, .throttle_low = 1,
        .mission_throttle_authorized = 1,
    };
    flight_app_set_arm_input(&f->app, &input);
    const SafetyRuntimeConfig safety = {
        .health_policy = {
            .camera = {.max_age_us = 100000}, .flow = {.max_age_us = 100000},
            .range = {.max_age_us = 100000}, .attitude = {.max_age_us = 100000},
            .gyro = {.max_age_us = 100000}, .accel = {.max_age_us = 100000},
            .msp = {.max_age_us = 100000},
        },
        .evidence_policy = {.flow_quality_min = 20, .range_quality_min = 20},
        .attitude_policy = {.max_abs_angle_deg = 5, .max_abs_rate_dps = 30},
        .position_hold_available = 1,
    };
    assert(flight_app_enable_safety(&f->app, &safety) == 0);
    assert(flight_app_enable_position_hold_recovery(&f->app, &f->hold) == 0);
    const AirborneConfig airborne = {
        .range_threshold_mm = 120, .confirm_sample_count = 3,
        .max_sample_gap_us = 40000,
    };
    assert(flight_app_enable_airborne_detection(&f->app, &airborne) == 0);
    assert(flight_app_enable_inverted_fall(&f->app) == 0);
}

static int tick(Fixture *f, MissionStepOutput *out)
{
    f->now += 20000;
    const HealthSourceInput link = {.timestamp_us = f->now, .observed = 1, .valid = 1};
    flight_app_set_msp_health(&f->app, &link);
    return takeoff_hover_mission_step(&f->mission, f->now, out);
}

static void start_and_climb(Fixture *f)
{
    assert(takeoff_hover_mission_start(&f->mission, &f->app, &f->hold, &config) == 0);
    MissionStepOutput out;
    assert(tick(f, &out) == 0);
    assert(sent[2] == 1000); /* The sequencer never overrides ARM wait. */
    assert(fabsf(f->hold.controller.core.height_target_m - 0.23f) < 0.00001f);
    assert(tick(f, &out) == 0);
    assert(sent[2] == 1570);
    for (int i = 0; i < 80 && f->mission.phase == TAKEOFF_HOVER_CLIMB; ++i) {
        if (observation.flow.distance_mm < 230) observation.flow.distance_mm += 2;
        assert(tick(f, &out) == 0);
    }
    assert(f->app.airborne);
    assert(f->mission.phase == TAKEOFF_HOVER_SETTLING);
    assert(sent[2] == 1570); /* Transition after send; next tick is feedback. */
    assert(f->app.throttle_phase == FLIGHT_THROTTLE_FEEDBACK);
    observation.flow.distance_mm = 230;
}

static void wait_hover(Fixture *f)
{
    MissionStepOutput out;
    for (int i = 0; i < 100 && f->mission.phase != TAKEOFF_HOVER_HOVERING; ++i)
        assert(tick(f, &out) == 0);
    assert(f->mission.phase == TAKEOFF_HOVER_HOVERING);
    assert(f->app.hover_throttle_valid && f->app.landing_hold_confirmed);
}

static void test_sequence(void)
{
    Fixture f;
    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    MissionStepOutput out;
    while (f.mission.phase != TAKEOFF_HOVER_LANDING) {
        assert(tick(&f, &out) == 0);
        assert(f.now - f.mission.hover_since_us <= config.hover_duration_us);
    }
    assert(f.app.landing_requested);
    assert(out.request_landing);
    const uint16_t landing_rc = f.app.hover_throttle_rc - 70;
    assert(tick(&f, &out) == 0);
    assert(sent[2] == landing_rc && channels_sent == 4);
    assert(f.app.safety.recovery.state == RECOVERY_STATE_LANDING);
    for (int i = 0; i < 10; ++i) assert(tick(&f, &out) == 0);
    assert(sent[2] == landing_rc);
    assert(f.mission.phase == TAKEOFF_HOVER_LANDING); /* Never claim landed. */
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == -1);
}

static void test_initial_1700_feedback_anchor(void)
{
    Fixture f;
    setup(&f);
    TakeoffHoverConfig initial = config;
    initial.calibrated_hover_rc = 1700; /* User estimate, not calibrated force. */
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &initial) == 0);
    MissionStepOutput out;
    assert(tick(&f, &out) == 0 && sent[2] == 1000);
    assert(tick(&f, &out) == 0 && sent[2] == 1770);
    assert(f.app.output_config.hover_anchor_enabled);
    assert(f.app.output_config.hover_reference_rc == 1700);
    for (int j = 0; j < 80 && f.mission.phase == TAKEOFF_HOVER_CLIMB; ++j) {
        if (observation.flow.distance_mm < 230) observation.flow.distance_mm += 2;
        assert(tick(&f, &out) == 0);
    }
    assert(f.mission.phase == TAKEOFF_HOVER_SETTLING && sent[2] == 1770);
    observation.flow.distance_mm = 230;
    const uint16_t previous = sent[2];
    assert(tick(&f, &out) == 0);
    /* Legacy slope 1000/2.8 RC/N; 20ms downward limit <18 RC. */
    assert(sent[2] >= previous - 18 && sent[2] <= previous + 25);
    wait_hover(&f);
    const uint16_t confirmed = f.app.hover_throttle_rc;
    assert(confirmed > 1600 && confirmed < 1900);
    assert(f.app.output_config.hover_reference_rc == 1700);
    /* Confirmation freezes a landing sample; do not re-anchor and double
     * count the existing feedback integral. */
    flight_app_request_landing(&f.app);
    assert(flight_app_step(&f.app, f.now + 20000, &out) == 0);
    assert(sent[2] == confirmed - 70 && channels_sent == 4);
}

static void test_actual_arm_gate(void)
{
    Fixture f;
    setup(&f);
    f.sensors.arm_feedback_enabled = 0;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == -1);
    f.sensors.arm_feedback_enabled = 1;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == 0);
    fc_armed = 0;
    MissionStepOutput out;
    assert(tick(&f, &out) == 0);
    for (int i = 0; i < 8; ++i) {
        assert(tick(&f, &out) == 0);
        assert(f.app.arm_output.arm); /* Command is NOT confirmation. */
        assert(channels_sent == 5 && sent[4] == 1000 && sent[2] == 1000);
        assert(!f.app.flight_protection_latched && !f.mission.climb_started);
        assert(!f.app.landing_requested);
    }
    fc_armed = 1;
    fc_arm_valid = 0;
    assert(tick(&f, &out) == 0);
    assert(sent[2] == 1000 && !f.app.flight_protection_latched);
    fc_arm_valid = 1;
    fc_arm_stamp = f.now - 100001;
    assert(tick(&f, &out) == 0); /* Expired armed=1 is not permission. */
    assert(sent[2] == 1000 && !f.app.flight_protection_latched);
    fc_arm_stamp = f.now + 100000;
    assert(tick(&f, &out) == 0); /* Future with no completion proof. */
    assert(sent[2] == 1000 && !f.app.flight_protection_latched);
    fc_arm_stamp = 0;
    completion_delta = 3000; /* Real blocking read: received after entry. */
    assert(tick(&f, &out) == 0);
    assert(sent[2] == 1570 && f.app.flight_protection_latched);
    assert(f.mission.climb_started);
    completion_delta = 0;
    fc_armed = 0; /* Receiver kill/FC unarmed: never send another ARM. */
    int before = send_count;
    assert(tick(&f, &out) == -7); /* No confirmed landing anchor yet. */
    assert(send_count == before && out.request_landing);
    assert(f.app.flight_protection_latched);

    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    fc_arm_valid = 0;
    assert(tick(&f, &out) == -8);
    assert(f.app.landing_requested && channels_sent == 4);
    assert(sent[2] == f.app.hover_throttle_rc - 70 && sent[2] > 1000);
    fc_armed = 0;
    fc_arm_valid = 1;
    assert(tick(&f, &out) == -8);
    assert(channels_sent == 4 && sent[2] > 1000);
    observation.flight.roll_deg = 110;
    for (int i = 0; i < 32; ++i) assert(tick(&f, &out) != 0);
    assert(f.app.inverted_fall_disarm_latched && channels_sent == 5);
    assert(sent[2] == 1000 && sent[4] == 2000);

    setup(&f);
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == 0);
    assert(tick(&f, &out) == 0);
    transport_error = 1;
    before = send_count;
    assert(tick(&f, &out) == -6); /* First released frame may be partially sent. */
    assert(f.app.flight_protection_latched && send_count == before + 1);
    assert(sent[2] == 1570); /* No extra ground DISARM after send failure. */

    setup(&f);
    fc_armed = 0;
    observation.flow.distance_mm = 1000;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == 0);
    assert(tick(&f, &out) == 0 && sent[2] == 1000);
    assert(tick(&f, &out) == 0 && sent[2] == 1000);
    before = send_count;
    assert(tick(&f, &out) == -7); /* Range-based airborne cannot bypass gate. */
    assert(f.app.airborne && f.app.flight_protection_latched);
    assert(out.request_landing && send_count == before);
}

static void test_blind_entry_wait_and_handoff(void)
{
    Fixture f;
    setup(&f);
    observation.flow.distance_mm = 30; /* Synthetic takeoff-pose clearance. */
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == 0);
    const PositionHoldController before = f.hold.controller;
    MissionStepOutput out;
    for (int i = 0; i < 10; ++i) {
        const int sends = send_count;
        assert(tick(&f, &out) == 0);
        assert(send_count == sends + 1); /* One existing ground-stop frame. */
        assert(f.mission.phase == TAKEOFF_HOVER_WAIT_CONTROL);
        assert(out.waiting_for_position_entry && !out.control_valid);
        assert(!f.app.flight_protection_latched && !f.app.landing_requested);
        assert(sent[2] == 1000 && sent[4] == 2000 && channels_sent == 5);
        assert(!f.mission.target_set && !f.mission.climb_started);
        assert(f.app.safety.recovery.state == RECOVERY_STATE_IDLE);
        assert(f.app.safety.health.flow.state == HEALTH_SOURCE_INVALID);
        assert(f.app.safety.health.range.state == HEALTH_SOURCE_INVALID);
        assert(memcmp(&before, &f.hold.controller, sizeof(before)) == 0);
    }
    assert(f.app.arm_output.arm && f.app.arm_feedback_confirmed);
    observation.flow.distance_mm = 100;
    observation.flow.range_valid = 1;
    assert(tick(&f, &out) == 0); /* Range alone cannot latch XY unavailable. */
    assert(!f.hold.controller.core.active && !f.hold.controller.core.horizontal_latched);
    observation.flow.flow_valid = 1;
    const int sends = send_count;
    assert(tick(&f, &out) == 0);
    assert(send_count == sends + 1 && f.mission.phase == TAKEOFF_HOVER_CLIMB);
    assert(f.hold.controller.core.active && !f.hold.wait_for_entry);
    assert(!f.hold.controller.core.horizontal_latched && sent[2] == 1570);
    assert(f.app.safety.recovery.state == RECOVERY_STATE_IDLE);
    PositionHoldHeightState height;
    assert(position_hold_controller_height_state(&f.hold.controller, &height) == 0);
    assert(fabsf(height.height_above_takeoff_m - 0.07f) < 0.00001f);
    assert(fabsf(height.target_above_takeoff_m - 0.2f) < 0.00001f);
    assert(height.ground_above_takeoff_m == 0);
    const uint64_t engaged = f.hold.controller.core.engaged_ms;
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    observation.flight.gyro_valid = 0;
    const int prior = send_count;
    assert(tick(&f, &out) == -3);
    assert(send_count == prior && out.request_landing);
    assert(!out.waiting_for_position_entry && f.hold.controller.core.active);
    assert(f.hold.controller.core.engaged_ms == engaged);
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
}

static void test_entry_wait_does_not_bypass_safety(void)
{
    Fixture f;
    setup(&f);
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == 0);
    MissionStepOutput out;
    assert(tick(&f, &out) == 0);
    FlightImpactObservation impact;
    assert(flight_app_report_impact_event(&f.app, 1, 1, 1, 1, 1,
        IMPACT_SOURCE_UNKNOWN_EXTERNAL, &impact) == 0);
    assert(tick(&f, &out) == -8);
    assert(f.app.safety.recovery.state == RECOVERY_STATE_ATTITUDE);
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED && f.app.landing_requested);
    assert(!f.hold.controller.core.active && sent[2] == 1000);

    setup(&f);
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == 0);
    assert(tick(&f, &out) == 0);
    flight_app_set_aircraft_state(&f.app, 1, 1);
    const int sends = send_count;
    assert(tick(&f, &out) == -8); /* Safety descends, normal mission interrupted. */
    assert(send_count == sends + 1 && out.request_landing);
    assert(sent[2] == config.calibrated_hover_rc - 70 && channels_sent == 4);
    assert(!f.hold.controller.core.active && f.app.flight_protection_latched);

    setup(&f);
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    observation.flight.gyro_valid = 0;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == 0);
    assert(tick(&f, &out) == -8); /* Only expected flow/range wait is benign. */
    assert(f.app.safety.recovery.state == RECOVERY_STATE_ATTITUDE);
    assert(!f.hold.controller.core.active && f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);

    setup(&f);
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == 0);
    assert(tick(&f, &out) == 0);
    flight_app_request_landing(&f.app); /* Cancel before launch. */
    assert(tick(&f, &out) == -8);
    observation.flow.range_valid = observation.flow.flow_valid = 1;
    observation.flow.distance_mm = 100;
    for (int i = 0; i < 3; ++i) {
        assert(tick(&f, &out) == -8);
        assert(!f.app.flight_protection_latched && sent[2] == 1000);
    } /* Later good data cannot restart a cancelled ground launch. */
}

static void test_safety_and_missing_observations(void)
{
    Fixture f;
    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    MissionStepOutput out;
    observation.flight.roll_deg = 10;
    assert(tick(&f, &out) == 0);
    assert(f.app.safety.recovery.state == RECOVERY_STATE_ATTITUDE);
    assert(f.mission.phase == TAKEOFF_HOVER_SETTLING);
    assert(!f.mission.stable_candidate && !f.app.landing_requested);
    observation.flight.roll_deg = 0;
    /* Recovery keeps priority; no normal-sequence landing during recovery. */
    for (int i = 0; i < 20; ++i) assert(tick(&f, &out) == 0);
    assert(f.mission.phase == TAKEOFF_HOVER_SETTLING);
    assert(!f.app.landing_requested);

    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    frozen_stamp = f.now;
    for (int i = 0; i < 4; ++i) assert(tick(&f, &out) == 0);
    assert(f.mission.phase == TAKEOFF_HOVER_SETTLING);
    assert(!f.app.landing_requested);
    frozen_stamp = 0;
    wait_hover(&f); /* Full stable confirmation must run again. */
    assert(f.now == f.mission.hover_since_us);
}

static void test_errors_keep_safety_alive(void)
{
    Fixture f;
    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    MissionStepOutput out;
    int before = send_count;
    snapshot_error = -1;
    assert(tick(&f, &out) == -2);
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED && f.app.landing_requested);
    assert(send_count == before);
    snapshot_error = 0;
    assert(tick(&f, &out) == -8); /* Interrupted sequence still runs FlightApp. */
    assert(send_count == before + 1 && channels_sent == 4);
    assert(sent[2] == f.app.hover_throttle_rc - 70);

    observation.flight.roll_deg = 110;
    for (int i = 0; i < 32; ++i) assert(tick(&f, &out) != 0);
    assert(f.app.inverted_fall_disarm_latched);
    assert(channels_sent == 5 && sent[2] == 1000 && sent[4] == 2000);

    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    transport_error = 1;
    before = send_count;
    const uint64_t last_success = f.app.last_sent_throttle_timestamp_us;
    const float last_feedback = f.app.feedback_throttle_rc;
    assert(tick(&f, &out) == -6);
    assert(send_count == before + 1); /* No extra stop frame. */
    assert(f.app.last_sent_throttle_timestamp_us == last_success);
    assert(f.app.feedback_throttle_rc == last_feedback);
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);

    setup(&f);
    start_and_climb(&f);
    f.now += 60000; /* Missing control interval; do not credit it as hover. */
    assert(tick(&f, &out) == -8); /* Initial baseline permits safety descent. */
    assert(f.app.landing_requested && f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
    assert(!f.app.inverted_fall_disarm_latched);

    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    const uint64_t repeated = f.now;
    before = send_count;
    assert(takeoff_hover_mission_step(&f.mission, repeated, &out) == -2);
    assert(send_count == before); /* Invalid clock is not a new snapshot. */
    assert(f.app.landing_requested && f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);

    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    assert(position_hold_controller_set_horizontal_target(&f.hold.controller,
        (HorizontalTarget){.mode = HORIZONTAL_TARGET_POSITION, .north = 0.1f}) == 0);
    assert(tick(&f, &out) == -8);
    assert(f.app.landing_requested && f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
}

static void test_unobserved_safety_descent(void)
{
    Fixture f;
    MissionStepOutput out;
    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    const uint16_t frozen = f.app.hover_throttle_rc - 70;
    /* Force a real task admission error, with no stale task command eligible.
     * Pose and link remain fresh. FlightRuntime must still return task error. */
    f.hold.controller.core.range_fault = 1;
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    int before = send_count;
    assert(tick(&f, &out) == -3);
    assert(send_count == before + 1 && f.app.runtime.control_sent);
    assert(out.state == MISSION_STATE_FAILED && out.fault_code);
    assert(out.control_valid && out.control.valid && out.request_landing);
    assert(!out.request_position_hold && !out.control.arm_valid);
    assert(!out.control.thrust_valid && out.control.throttle_us_valid);
    assert(out.control.timestamp_us == f.now && out.control.throttle_us == frozen);
    assert(out.control.roll_target_rad == 0 && out.control.pitch_target_rad == 0 &&
           out.control.yaw_rate_rad_s == 0);
    assert(channels_sent == 4 && sent[0] == 1500 && sent[1] == 1500 &&
           sent[2] == frozen && sent[3] == 1500);
    assert(!f.app.inverted_fall_disarm_latched);
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
    for (int j = 0; j < 4; ++j) {
        before = send_count;
        assert(tick(&f, &out) == -3);
        assert(send_count == before + 1 && sent[2] == frozen && channels_sent == 4);
    }
    /* Sending failed descent must not append low throttle/DISARM. */
    transport_error = 1;
    before = send_count;
    assert(tick(&f, &out) == -6);
    assert(send_count == before + 1 && channels_sent == 4 && sent[2] == frozen);
    transport_error = 0;

    /* Missing posture, unhealthy link, failed snapshot or missing baseline
     * cannot be patched over with the last successful safety frame. */
    before = send_count;
    observation.flight.attitude_valid = 0;
    assert(tick(&f, &out) == -3);
    assert(send_count == before && !f.app.runtime.control_sent);
    observation.flight.attitude_valid = 1;
    snapshot_error = -1;
    assert(tick(&f, &out) == -2 && send_count == before);
    snapshot_error = 0;

    setup(&f);
    start_and_climb(&f);
    f.hold.controller.core.range_fault = 1;
    f.app.hover_throttle_valid = 0; /* No admitted RC basis for request. */
    before = send_count;
    assert(tick(&f, &out) == -3 && send_count == before);

    setup(&f);
    start_and_climb(&f);
    f.hold.controller.core.range_fault = 1;
    f.now += 20000;
    const HealthSourceInput bad_link = {.timestamp_us = f.now, .observed = 1, .valid = 0};
    flight_app_set_msp_health(&f.app, &bad_link);
    before = send_count;
    assert(flight_app_step(&f.app, f.now, &out) == -3 && send_count == before);

    setup(&f);
    start_and_climb(&f);
    f.hold.controller.core.range_fault = 1;
    fc_armed = 0;
    before = send_count;
    assert(tick(&f, &out) == -3 && send_count == before);
    assert(f.app.landing_requested && !f.app.inverted_fall_disarm_latched);

    setup(&f);
    start_and_climb(&f);
    f.hold.controller.core.range_fault = 1;
    observation.flight.gyro_valid = 0;
    before = send_count;
    assert(tick(&f, &out) == -3 && send_count == before);

    /* Attitude priority is not bypassed by the new landing command. */
    setup(&f);
    start_and_climb(&f);
    f.hold.controller.core.range_fault = 1;
    observation.flight.roll_deg = 10;
    before = send_count;
    assert(tick(&f, &out) == -3 && send_count == before);
    assert(f.app.safety.recovery.state == RECOVERY_STATE_ATTITUDE);
    observation.flight.roll_deg = 110;
    for (int j = 0; j < 32; ++j) assert(tick(&f, &out) != 0);
    assert(f.app.inverted_fall_disarm_latched && channels_sent == 5);
    assert(sent[2] == 1000 && sent[4] == 2000);
}

static void test_explicit_configuration(void)
{
    Fixture f;
    setup(&f);
    TakeoffHoverConfig invalid = config;
    invalid.target_height_m = NAN;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &invalid) == -1);
    invalid = config;
    invalid.hover_duration_us = 0;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &invalid) == -1);
    assert(f.app.throttle_phase == FLIGHT_THROTTLE_FEEDBACK);
    invalid = config;
    invalid.max_observation_gap_us = 100001;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &invalid) == -1);
    f.hold.controller.takeoff_reference_set = 0;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &config) == -1);
    assert(!f.mission.started);
}

static void test_no_height_progress_timeout(void)
{
    Fixture f;
    setup(&f);
    TakeoffHoverConfig short_climb = config;
    short_climb.takeoff_timeout_us = 100000;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &short_climb) == 0);
    MissionStepOutput out;
    int rc = 0;
    for (int i = 0; i < 10 && rc == 0; ++i) rc = tick(&f, &out);
    assert(rc == -8 && out.request_landing);
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
    assert(!f.app.airborne && f.app.flight_protection_latched);
    assert(!f.app.inverted_fall_disarm_latched);
    assert(sent[2] == config.calibrated_hover_rc - 70);
    assert(channels_sent == 4); /* Timeout now selects safety BEFORE send. */
    const int before = send_count;
    assert(tick(&f, &out) == -8); /* Safety uses initial hover RC, not stop. */
    assert(send_count == before + 1 && sent[2] == config.calibrated_hover_rc - 70);
    assert(channels_sent == 4 && !out.request_position_hold);
}

static void test_step_terrain_keeps_takeoff_height(void)
{
    Fixture f;
    setup(&f);
    TakeoffHoverConfig high = config;
    high.target_height_m = 0.97f;
    high.hover_duration_us = 1000000;
    observation.flow.distance_mm = 1000;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &high) == 0);
    MissionStepOutput out;
    for (int i = 0; i < 3; ++i) assert(tick(&f, &out) == 0);
    assert(f.mission.phase == TAKEOFF_HOVER_SETTLING);
    wait_hover(&f);
    /* Flat surfaces + a 0.3m step only, not a slope/terrain-following goal. */
    observation.flow.distance_mm = 700;
    assert(tick(&f, &out) == 0);
    assert(f.mission.phase == TAKEOFF_HOVER_SETTLING);
    assert(!f.app.landing_requested);
    for (int i = 0; i < 20; ++i) assert(tick(&f, &out) == 0);
    PositionHoldHeightState height;
    assert(position_hold_controller_height_state(&f.hold.controller, &height) == 0);
    assert(fabsf(height.height_above_takeoff_m - 0.97f) < 0.001f);
    assert(fabsf(height.target_above_takeoff_m - 0.97f) < 0.001f);
    assert(fabsf(height.ground_above_takeoff_m - 0.3f) < 0.001f);
    assert(!f.app.landing_requested);
}

static void start_blind(Fixture *f, uint64_t timeout_us)
{
    setup(f);
    position_hold_controller_reset(&f->hold.controller);
    assert(position_hold_controller_set_takeoff_reference(&f->hold.controller, 0.010f) == 0);
    observation.flow.raw_distance_mm = observation.flow.distance_mm = 20;
    /* SensorManager rejects this blind-zone plateau before adding offset. */
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    TakeoffHoverConfig acceptance = config;
    acceptance.calibrated_hover_rc = 1700;
    acceptance.target_height_m = FIRST_STAGE_TAKEOFF_HEIGHT_M;
    acceptance.takeoff_timeout_us = 6000000; /* Synthetic slow ascent. */
    acceptance.hover_duration_us = 2000000; /* Leave room for the terrain test. */
    acceptance.blind_takeoff_timeout_us = timeout_us; /* Synthetic test timing. */
    assert(takeoff_hover_mission_start(&f->mission, &f->app, &f->hold, &acceptance) == 0);
}

static void launch_blind(Fixture *f, MissionStepOutput *out)
{
    assert(tick(f, out) == 0 && sent[2] == 1000);
    assert(!f->app.blind_takeoff_started && !f->app.flight_protection_latched);
    assert(tick(f, out) == 0 && sent[2] == 1770);
    assert(f->app.blind_takeoff_started && f->app.flight_protection_latched);
    assert(f->mission.phase == TAKEOFF_HOVER_BLIND_CLIMB);
    assert(f->mission.climb_since_us == f->app.blind_takeoff_since_us);
    assert(!out->request_position_hold && !out->waiting_for_position_entry);
    assert(out->control_valid && out->control.timestamp_us == f->now);
    assert(!out->control.thrust_valid && !out->control.arm_valid);
    assert(out->control.roll_target_rad == 0 && out->control.pitch_target_rad == 0 &&
           out->control.yaw_rate_rad_s == 0);
    assert(!f->hold.controller.core.active && !f->mission.target_set);
}

static void test_blind_launch_400mm_handoff(void)
{
    Fixture f;
    start_blind(&f, 1000000);
    const PositionHoldController before = f.hold.controller;
    MissionStepOutput out;
    launch_blind(&f, &out);
    const uint64_t launch_us = f.app.blind_takeoff_since_us;
    for (int i = 0; i < 5; ++i) {
        const int sends = send_count;
        assert(tick(&f, &out) == 0);
        assert(send_count == sends + 1 && sent[2] == 1770 && channels_sent == 4);
        assert(f.app.safety.health.range.state == HEALTH_SOURCE_INVALID);
        assert(f.app.safety.health.flow.state == HEALTH_SOURCE_INVALID);
        assert(!out.request_flow_serial_reopen && !out.committed_segment);
        assert(memcmp(&before, &f.hold.controller, sizeof(before)) == 0);
    }
    observation.flow.raw_distance_mm = 22;
    observation.flow.distance_mm = 82; /* Corrected 22+60; parser test covers conversion. */
    observation.flow.range_valid = 1;
    assert(tick(&f, &out) == 0 && sent[2] == 1770);
    assert(!f.hold.controller.core.active && !f.hold.controller.core.horizontal_latched);
    observation.flow.flow_valid = 1;
    const int sends = send_count;
    assert(tick(&f, &out) == 0 && send_count == sends + 1);
    assert(f.app.blind_takeoff_consumed && f.mission.phase == TAKEOFF_HOVER_CLIMB);
    assert(f.hold.controller.core.active && !f.hold.wait_for_entry);
    PositionHoldHeightState height;
    assert(position_hold_controller_height_state(&f.hold.controller, &height) == 0);
    assert(fabsf(height.height_above_takeoff_m - 0.072f) < 1e-6f);
    assert(fabsf(height.target_above_takeoff_m - 0.400f) < 1e-6f);
    assert(fabsf(f.hold.controller.core.height_target_m - 0.410f) < 1e-6f);
    assert(f.mission.climb_since_us == launch_us); /* Entry does not restart the takeoff timer. */
    for (int i = 0; i < 210 && f.mission.phase == TAKEOFF_HOVER_CLIMB; ++i) {
        if (observation.flow.distance_mm < 410) observation.flow.distance_mm += 2;
        assert(tick(&f, &out) == 0);
    }
    assert(f.mission.phase == TAKEOFF_HOVER_SETTLING && f.app.airborne);
    assert(f.app.throttle_phase == FLIGHT_THROTTLE_FEEDBACK);
    observation.flow.distance_mm = 410;
    wait_hover(&f);
    for (int i = 0; i < 20; ++i) assert(tick(&f, &out) == 0); /* Let ascent vz settle. */
    assert(position_hold_controller_height_state(&f.hold.controller, &height) == 0);
    assert(fabsf(height.height_above_takeoff_m - 0.400f) < 0.001f);

    /* A 0.2m step below the 0.4m vehicle: target/aircraft altitude unchanged. */
    observation.flow.distance_mm = 210;
    assert(tick(&f, &out) == 0);
    for (int i = 0; i < 15; ++i) assert(tick(&f, &out) == 0);
    assert(position_hold_controller_height_state(&f.hold.controller, &height) == 0);
    assert(fabsf(height.height_above_takeoff_m - 0.400f) < 0.002f);
    assert(fabsf(height.target_above_takeoff_m - 0.400f) < 1e-6f);
    assert(fabsf(height.ground_above_takeoff_m - 0.200f) < 0.002f);

    /* Later bad sources never return to the initial posture-only launch. */
    f.hold.controller.core.range_fault = 1;
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    assert(tick(&f, &out) == -3 && f.app.landing_requested);
    assert(sent[2] == f.app.hover_throttle_rc - 70 && channels_sent == 4);
    assert(f.app.blind_takeoff_consumed && !f.app.safety.takeoff_entry_window);
}

static void test_blind_arm_permissions_and_timeout(void)
{
    Fixture f;
    MissionStepOutput out;
    start_blind(&f, 100000);
    fc_armed = 0;
    for (int i = 0; i < 12; ++i) {
        assert(tick(&f, &out) == 0 && sent[2] == 1000 && channels_sent == 5);
        if (i) assert(sent[4] == 1000); /* Actual low-throttle ARM handshake. */
        assert(!f.app.blind_takeoff_started && !f.app.flight_protection_latched);
    }
    fc_armed = 1; fc_arm_valid = 0;
    assert(tick(&f, &out) == 0 && sent[2] == 1000);
    fc_arm_valid = 1; fc_arm_stamp = f.now - 100001;
    assert(tick(&f, &out) == 0 && sent[2] == 1000);
    fc_arm_stamp = 0;
    f.app.arm_input.mission_throttle_authorized = 0;
    assert(tick(&f, &out) == 0 && sent[2] == 1000);
    assert(!f.app.blind_takeoff_started);
    f.app.arm_input.mission_throttle_authorized = 1;
    assert(tick(&f, &out) == 0 && sent[2] == 1770);
    const uint64_t start = f.app.blind_takeoff_since_us;
    for (int i = 0; i < 4; ++i) assert(tick(&f, &out) == 0 && sent[2] == 1770);
    const int before = send_count;
    assert(tick(&f, &out) == -8); /* At deadline: descent SAME tick, no extra climb. */
    assert(f.now - start == 100000 && send_count == before + 1);
    assert(out.request_landing && f.app.safety.recovery.state == RECOVERY_STATE_LANDING);
    assert(sent[2] == 1630 && channels_sent == 4 && !out.control.arm_valid);
    observation.flow.range_valid = observation.flow.flow_valid = 1;
    observation.flow.distance_mm = 82;
    assert(tick(&f, &out) == -8 && sent[2] == 1630);
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED); /* No late-data restart. */

    start_blind(&f, 100000);
    launch_blind(&f, &out);
    f.app.arm_input.mission_throttle_authorized = 0;
    assert(tick(&f, &out) == -8 && sent[2] == 1630 && channels_sent == 4);

    start_blind(&f, 100000);
    launch_blind(&f, &out);
    observation.flow.range_valid = 1; /* Flow absent at the height ceiling. */
    observation.flow.distance_mm = 400;
    assert(tick(&f, &out) == -8 && sent[2] == 1630 && channels_sent == 4);
    assert(!f.hold.controller.core.active && out.request_landing);

    start_blind(&f, 1000000);
    launch_blind(&f, &out);
    observation.flow.range_valid = 1;
    observation.flow.distance_mm = 200;
    for (int i = 0; i < 4; ++i) assert(tick(&f, &out) == 0 && sent[2] == 1770);
    assert(f.app.airborne && !f.hold.controller.core.active);
    assert(f.app.safety.recovery.state == RECOVERY_STATE_IDLE && !f.app.landing_requested);
    assert(f.app.safety.takeoff_entry_window); /* Range airborne cannot fake XY entry. */
    observation.flow.flow_valid = 1;
    assert(tick(&f, &out) == 0 && f.app.blind_takeoff_consumed);
    assert(f.mission.phase == TAKEOFF_HOVER_CLIMB);

    start_blind(&f, 100000);
    launch_blind(&f, &out);
    for (int i = 0; i < 4; ++i) assert(tick(&f, &out) == 0);
    observation.flow.range_valid = observation.flow.flow_valid = 1;
    observation.flow.distance_mm = 82;
    assert(tick(&f, &out) == -8 && sent[2] == 1630); /* First entry AT deadline cannot revive +70. */
    assert(f.app.landing_requested && channels_sent == 4);

    start_blind(&f, 1000000);
    launch_blind(&f, &out);
    f.now += 60000; /* A scheduler gap cannot be credited as blind climb. */
    assert(tick(&f, &out) == -8 && sent[2] == 1630 && channels_sent == 4);

    start_blind(&f, 1000000);
    assert(tick(&f, &out) == 0 && sent[2] == 1000);
    flight_app_request_landing(&f.app); /* Cancel before first thrust release. */
    for (int i = 0; i < 3; ++i) {
        assert(tick(&f, &out) == -8 && sent[2] == 1000);
        assert(!f.app.blind_takeoff_started && !f.app.flight_protection_latched);
    }
}

static void test_blind_configuration_is_explicit(void)
{
    Fixture f;
    setup(&f);
    assert(flight_app_begin_blind_takeoff(&f.app, 1700, 0, 0.4f) == -1);
    assert(flight_app_begin_blind_takeoff(&f.app, 1700, 100000, NAN) == -1);
    assert(flight_app_begin_blind_takeoff(&f.app, 1700, 100000, 0.02f) == -1);
    assert(f.app.throttle_phase == FLIGHT_THROTTLE_FEEDBACK);
    TakeoffHoverConfig bad = config;
    bad.blind_takeoff_timeout_us = bad.takeoff_timeout_us + 1;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &bad) == -1);
    assert(!f.mission.started && !f.app.blind_takeoff_enabled);
    bad.blind_takeoff_timeout_us = 100000;
    f.app.output_config.roll_pitch_mode = CONTROL_ROLL_PITCH_RATE;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &bad) == -1);
    assert(f.app.throttle_phase == FLIGHT_THROTTLE_FEEDBACK);
    assert(!f.app.blind_takeoff_enabled && !f.hold.wait_for_entry);
}

static void test_blind_failures_keep_safety(void)
{
    Fixture f;
    MissionStepOutput out;
    for (unsigned failure = 0; failure < 6; ++failure) {
        start_blind(&f, 1000000);
        launch_blind(&f, &out);
        const int sends = send_count;
        if (failure == 0) observation.flight.gyro_valid = 0;
        if (failure == 1) observation.flight.attitude_valid = 0;
        if (failure == 2) fc_arm_valid = 0;
        if (failure == 3) snapshot_error = -1;
        if (failure == 4) observation.flight.gyro_rad_s[0] = NAN;
        if (failure == 5) {
            const HealthSourceInput bad = {.timestamp_us = f.now + 20000,
                                           .observed = 1, .valid = 0};
            flight_app_set_msp_health(&f.app, &bad);
            f.now += 20000;
            assert(takeoff_hover_mission_step(&f.mission, f.now, &out) < 0);
        } else assert(tick(&f, &out) < 0);
        assert(f.app.landing_requested && send_count == sends);
        assert(f.app.flight_protection_latched && !f.app.inverted_fall_disarm_latched);
    }
    start_blind(&f, 1000000);
    assert(tick(&f, &out) == 0);
    transport_error = 1;
    const int before = send_count;
    assert(tick(&f, &out) == -6 && send_count == before + 1 && sent[2] == 1770);
    assert(f.app.blind_takeoff_started && f.app.flight_protection_latched);
    transport_error = 0;
    assert(tick(&f, &out) == -8 && sent[2] == 1630 && channels_sent == 4);

    start_blind(&f, 1000000);
    launch_blind(&f, &out);
    assert(safety_runtime_report_impact(&f.app.safety, IMPACT_SOURCE_UNKNOWN_EXTERNAL) == 0);
    const int impact_sends = send_count;
    assert(tick(&f, &out) < 0 && send_count == impact_sends);
    assert(f.app.safety.recovery.state == RECOVERY_STATE_ATTITUDE);
    observation.flight.roll_deg = 110;
    for (unsigned i = 0; i < 32; ++i) assert(tick(&f, &out) != 0);
    assert(f.app.inverted_fall_disarm_latched);
    assert(channels_sent == 5 && sent[2] == 1000 && sent[4] == 2000);
}

static TakeoffHoverConfig forward_config(void)
{
    TakeoffHoverConfig c = config;
    c.calibrated_hover_rc = 1700;
    c.target_height_m = FIRST_STAGE_TAKEOFF_HEIGHT_M;
    c.forward_distance_m = FIRST_STAGE_FORWARD_DISTANCE_M;
    c.forward_target_speed_m_s = 0.25f; /* Synthetic, NOT flight tuning. */
    c.forward_max_tracking_error_m = 0.2f;
    c.forward_timeout_us = 10000000;
    return c;
}

static void start_forward(Fixture *f, float launch_heading)
{
    setup(f);
    position_hold_controller_reset(&f->hold.controller);
    assert(position_hold_controller_set_takeoff_reference(&f->hold.controller, 0.010f) == 0);
    observation.flow.raw_distance_mm = observation.flow.distance_mm = 20;
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    TakeoffHoverConfig c = forward_config();
    c.blind_takeoff_timeout_us = 1000000;
    c.takeoff_timeout_us = 6000000;
    assert(takeoff_hover_mission_start(&f->mission, &f->app, &f->hold, &c) == 0);
    MissionStepOutput out;
    observation.flight.yaw_deg = 15; /* A ground-low tick is NOT takeoff heading. */
    assert(tick(f, &out) == 0 && sent[2] == 1000);
    assert(!f->app.takeoff_heading_sampled);
    observation.flight.yaw_deg = launch_heading;
    assert(tick(f, &out) == 0 && sent[2] == 1770);
    assert(f->app.takeoff_heading_sampled && f->app.takeoff_heading_valid);
    assert(f->app.takeoff_heading_deg == launch_heading);
    observation.flight.yaw_deg = 0; /* Later heading does NOT rotate the route. */
    assert(tick(f, &out) == 0 && !f->hold.controller.core.active);
    observation.flow.raw_distance_mm = 22;
    observation.flow.distance_mm = 82;
    observation.flow.range_valid = observation.flow.flow_valid = 1;
    assert(tick(f, &out) == 0);
    assert(f->app.blind_takeoff_consumed);
    assert(fabsf(f->hold.controller.core.yaw_hold_deg) < 1e-6f);
    for (unsigned i = 0; i < 270 && f->mission.phase != TAKEOFF_HOVER_FORWARD; ++i) {
        if (observation.flow.distance_mm < 410) observation.flow.distance_mm += 2;
        assert(tick(f, &out) == 0);
    }
    assert(f->mission.phase == TAKEOFF_HOVER_FORWARD);
    assert(f->app.horizontal_motion_active && !f->app.landing_hold_confirmed);
    assert(!f->app.landing_requested && f->mission.forward_progress_m == 0);
}

static void test_forward_heading_ramp_and_destination(void)
{
    Fixture f;
    start_forward(&f, 90); /* Forward at takeoff -> +E, not later yaw=0 -> +N. */
    MissionStepOutput out;
    float previous = 0;
    int crossed = 0, candidate_seen = 0;
    for (unsigned i = 0; i < 420 && f.mission.phase == TAKEOFF_HOVER_FORWARD; ++i) {
        if (!crossed && f.mission.forward_progress_m > 0.35f) {
            observation.flow.distance_mm = 210; /* Cross a +200mm STEP, not slope. */
            crossed = 1;
        }
        /* Synthetic sensor-driven translation, no direct estimator writes.
         * Current yaw=0: X<0 means right/+E, Y=0 means no N velocity. */
        const float mock_speed = fminf(0.25f, fmaxf(-0.25f,
            4 * (f.mission.expected_east_m - f.hold.controller.core.position_east_m)));
        observation.flow.flow_rate_x_rad_s = -mock_speed /
            (observation.flow.distance_mm * 0.001f);
        const int reads = snapshot_count, sends = send_count;
        assert(tick(&f, &out) == 0);
        assert(snapshot_count == reads + 1 && send_count == sends + 1 && channels_sent == 4);
        assert(!out.control.arm_valid && !out.committed_segment);
        assert(f.mission.forward_progress_m - previous <= 0.00501f);
        assert(fabsf(f.mission.expected_north_m) < 1e-6f);
        assert(fabsf(f.hold.controller.core.height_target_m - 0.410f) < 1e-6f);
        if (f.hold.controller.core.vertical.candidate_count ||
            f.hold.controller.core.vertical.in_jump) {
            assert(f.mission.forward_progress_m == previous);
            candidate_seen = 1;
        }
        previous = f.mission.forward_progress_m;
    }
    assert(crossed && candidate_seen);
    assert(f.mission.phase == TAKEOFF_HOVER_DESTINATION_SETTLING);
    assert(f.mission.forward_progress_m == 1);
    assert(fabsf(f.mission.expected_east_m - 1) < 1e-6f);
    assert(f.hold.controller.core.position_east_m > 0.9f);
    assert(!f.app.landing_requested); /* Target arrival is NOT aircraft arrival. */
    for (unsigned i = 0; i < 100 && f.mission.phase != TAKEOFF_HOVER_LANDING; ++i) {
        const float mock_speed = fminf(0.25f, fmaxf(-0.25f,
            4 * (1 - f.hold.controller.core.position_east_m)));
        observation.flow.flow_rate_x_rad_s = -mock_speed / 0.210f;
        assert(tick(&f, &out) == 0);
    }
    assert(f.mission.phase == TAKEOFF_HOVER_LANDING);
    assert(!f.app.horizontal_motion_active && !f.app.horizontal_motion_cancelled);
    assert(f.app.landing_hold_confirmed && f.app.landing_requested);
    assert(fabsf(f.app.landing_hold_north_m) < 1e-6f);
    assert(fabsf(f.app.landing_hold_east_m - 1) < 1e-6f);
    PositionHoldHeightState z;
    assert(position_hold_controller_height_state(&f.hold.controller, &z) == 0);
    assert(fabsf(z.target_above_takeoff_m - 0.4f) < 1e-6f);
    assert(fabsf(z.height_above_takeoff_m - 0.4f) < 0.002f);
    assert(fabsf(z.ground_above_takeoff_m - 0.2f) < 0.002f);
    const uint16_t descent_rc = f.app.hover_throttle_rc - 70;
    const int reads = snapshot_count, sends = send_count;
    assert(tick(&f, &out) == 0);
    assert(snapshot_count == reads + 1 && send_count == sends + 1);
    assert(sent[2] == descent_rc && channels_sent == 4);
    assert(out.request_position_hold && f.app.safety.recovery.control_valid);
    assert(out.control.thrust_valid); /* Fresh destination XY, not level-only fallback. */
    assert(f.hold.controller.core.horizontal.target.mode == HORIZONTAL_TARGET_POSITION);
    assert(fabsf(f.hold.controller.core.horizontal.target.east - 1) < 1e-6f);
    assert(f.mission.phase == TAKEOFF_HOVER_LANDING); /* No touchdown/DONE claim. */
}

static void test_forward_cached_samples_and_timeout(void)
{
    Fixture f;
    MissionStepOutput out;
    start_forward(&f, 0);
    frozen_stamp = f.now;
    for (unsigned i = 0; i < 2; ++i) {
        assert(tick(&f, &out) == 0);
        assert(f.mission.forward_progress_m == 0);
    }
    frozen_stamp = 0;
    assert(tick(&f, &out) == 0);
    assert(f.mission.forward_progress_m > 0 && f.mission.forward_progress_m <= 0.00501f);
    /* Expire the configured deadline at the NEXT tick: no extra moving send. */
    f.mission.forward_since_us = f.now + 20000 - f.mission.config.forward_timeout_us;
    const uint16_t descent_rc = f.app.hover_throttle_rc - 70;
    const int sends = send_count, reads = snapshot_count;
    assert(tick(&f, &out) == -8);
    assert(send_count == sends + 1 && snapshot_count == reads + 1);
    assert(sent[2] == descent_rc && channels_sent == 4);
    assert(out.control.roll_target_rad == 0 && out.control.pitch_target_rad == 0);
    assert(f.app.horizontal_motion_cancelled && !f.app.horizontal_motion_active);
    assert(f.hold.controller.core.horizontal.target.mode == HORIZONTAL_TARGET_VELOCITY);
    assert(f.hold.controller.core.horizontal.target.north == 0 &&
           f.hold.controller.core.horizontal.target.east == 0);
    assert(!f.app.landing_hold_confirmed && !f.app.inverted_fall_disarm_latched);
    const float progress = f.mission.forward_progress_m;
    for (unsigned i = 0; i < 5; ++i) assert(tick(&f, &out) == -8);
    assert(f.mission.forward_progress_m == progress); /* Never resume. */
}

static void test_forward_safety_cancels_same_tick(void)
{
    for (unsigned cause = 0; cause < 10; ++cause) {
        Fixture f;
        MissionStepOutput out;
        start_forward(&f, -90);
        assert(tick(&f, &out) == 0);
        assert(f.hold.controller.core.horizontal.target.east < 0);
        if (cause == 0)
            assert(safety_runtime_report_impact(&f.app.safety, IMPACT_SOURCE_UNKNOWN_EXTERNAL) == 0);
        else if (cause == 1) observation.flow.flow_valid = 0;
        else if (cause == 2) observation.flow.range_valid = 0;
        else if (cause == 3) f.app.arm_input.mission_throttle_authorized = 0;
        else if (cause == 4) snapshot_error = 1;
        else if (cause == 5) observation.flight.roll_deg = 8;
        else if (cause == 6) assert(position_hold_controller_set_horizontal_target(&f.hold.controller,
                (HorizontalTarget){.mode = HORIZONTAL_TARGET_POSITION, .north = 0.5f}) == 0);
        else if (cause == 7) transport_error = 1;
        else if (cause == 8) fc_arm_valid = 0;
        else f.hold.controller.core.range_fault = 1;
        const int sends = send_count, reads = snapshot_count;
        assert(tick(&f, &out) < 0);
        assert(snapshot_count == reads + 1 && send_count <= sends + 1);
        assert(f.app.horizontal_motion_cancelled && !f.app.horizontal_motion_active);
        assert(f.app.landing_requested && !f.app.landing_hold_confirmed);
        assert(f.hold.controller.core.horizontal.target.mode == HORIZONTAL_TARGET_VELOCITY);
        assert(f.hold.controller.core.horizontal.target.north == 0 &&
               f.hold.controller.core.horizontal.target.east == 0);
        assert(!f.app.inverted_fall_disarm_latched);
        if (send_count > sends && cause != 7) {
            assert(channels_sent == 4 && sent[2] > 1000);
            assert(!out.control.arm_valid && out.control.roll_target_rad == 0 &&
                out.control.pitch_target_rad == 0);
        } else if (cause != 7) assert(!out.control_valid);
        const float progress = f.mission.forward_progress_m;
        snapshot_error = 0;
        transport_error = 0;
        fc_arm_valid = 1;
        f.hold.controller.core.range_fault = 0;
        observation.flow.flow_valid = observation.flow.range_valid = 1;
        observation.flight.roll_deg = 0;
        for (unsigned i = 0; i < 5; ++i) assert(tick(&f, &out) == -8);
        assert(f.mission.forward_progress_m == progress);
    }
}

static void test_forward_configuration_and_lag(void)
{
    for (unsigned bad = 0; bad < 7; ++bad) {
        Fixture f;
        setup(&f);
        TakeoffHoverConfig c = forward_config();
        if (bad == 0) c.forward_distance_m = NAN;
        if (bad == 1) c.forward_distance_m = -1;
        if (bad == 2) c.forward_distance_m = 3.1f;
        if (bad == 3) c.forward_target_speed_m_s = 0;
        if (bad == 4) c.forward_max_tracking_error_m = c.position_tolerance_m;
        if (bad == 5) c.forward_timeout_us = 0;
        if (bad == 6) c.forward_distance_m = 0; /* Reject half-enabled profile. */
        assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &c) == -1);
        assert(!f.mission.started && !f.app.output_config.hover_anchor_enabled);
    }
    Fixture f;
    start_forward(&f, 0);
    MissionStepOutput out;
    for (unsigned i = 0; i < 100 && !f.app.landing_requested; ++i)
        (void)tick(&f, &out); /* No sensor motion: pursuit error grows to explicit limit. */
    assert(f.app.landing_requested && f.app.horizontal_motion_cancelled);
    assert(f.mission.forward_progress_m <= f.mission.config.forward_max_tracking_error_m);
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
    assert(tick(&f, &out) == -8 && sent[2] == f.app.hover_throttle_rc - 70);
}

static void test_landing_blind_plateau_never_confirms_touchdown(void)
{
    Fixture f;
    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    MissionStepOutput out;
    while (f.mission.phase != TAKEOFF_HOVER_LANDING)
        assert(tick(&f, &out) == 0);
    const uint16_t landing_rc = f.app.hover_throttle_rc - 70;
    /* SensorManager preserves the rejected raw 20mm, fresh timestamps and
     * good quality, but clears BOTH valid bits before applying the offset.
     * The legacy touchdown path must not reinterpret that retained evidence.
     * Synthetic acceleration is deliberately not a ground-contact input. */
    observation.flow.raw_distance_mm = observation.flow.distance_mm = 20;
    observation.flow.flow_valid = observation.flow.range_valid = 0;
    observation.flight.accel_valid = 1;
    observation.flight.accel_raw_lsb[2] = 2048; /* No physical scale claim. */
    for (unsigned i = 0; i < 750; ++i) { /* 15s mock time, NOT a landing timeout. */
        const int reads = snapshot_count, sends = send_count;
        const int rc = tick(&f, &out);
        assert(rc == 0 || rc == -8 || rc == -3);
        assert(snapshot_count == reads + 1 && send_count == sends + 1);
        assert(channels_sent == 4 && sent[2] == landing_rc);
        assert(out.request_landing && !out.control.arm_valid);
        assert(!f.hold.controller.core.landed);
        assert(f.hold.controller.core.landing_touchdown_since_ms == 0);
        assert(f.app.airborne && f.app.flight_protection_latched);
        assert(!f.app.inverted_fall_disarm_latched);
        assert(f.mission.phase == TAKEOFF_HOVER_LANDING);
    }
    assert(f.hold.controller.core.landing_active); /* Exercise legacy branch. */
    /* Fresh FC disarmed observation can also result from airborne receiver
     * kill. It is not a contact/mission-success signal, nor host re-ARM. */
    fc_armed = 0;
    const int sends = send_count;
    assert(tick(&f, &out) < 0);
    assert(send_count == sends && !out.control_valid);
    assert(!f.hold.controller.core.landed && f.app.flight_protection_latched);
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
}

/* Synthetic IMU scale and stability thresholds, NOT hardware flight tuning. */
static FlightLandingConfig landing_config(void)
{
    return (FlightLandingConfig){.enabled = 1,
        .descent_confirm_us = 100000, .stable_confirm_us = 200000,
        .max_sample_gap_us = 40000, .retry_timeout_us = 6000000,
        .minimum_descent_m = .05f, .near_clearance_m = .10f,
        .max_angle_deg = 5, .angle_change_deg = 2, .max_rate_rad_s = .15f,
        .accel_one_g_lsb = 2048, .accel_norm_tolerance_lsb = 100,
        .accel_change_lsb = 40,
        .height_tolerance_m = .015f, .vertical_speed_tolerance_m_s = .08f,
        .position_tolerance_m = .03f, .horizontal_speed_tolerance_m_s = .05f};
}

static void landing_range(unsigned distance)
{
    observation.flow.distance_mm = distance;
    observation.flow.raw_distance_mm = distance - 60;
    observation.flow.range_valid = observation.flow.flow_valid = 1;
    observation.flow.micolink = observation.flow.range_offset_applied = 1;
}

static void landing_blind(void)
{
    observation.flow.raw_distance_mm = observation.flow.distance_mm = 20;
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    observation.flow.range_offset_applied = 0;
}

static void start_normal_landing(Fixture *f)
{
    setup(f);
    f->sensors.micolink_range_offset_mm = 60;
    f->sensors.micolink_min_raw_range_mm = 22;
    TakeoffHoverConfig c = config;
    c.landing = landing_config();
    assert(takeoff_hover_mission_start(&f->mission, &f->app, &f->hold, &c) == 0);
    MissionStepOutput out;
    assert(tick(f, &out) == 0);
    assert(tick(f, &out) == 0);
    for (unsigned i = 0; i < 150 && f->mission.phase != TAKEOFF_HOVER_LANDING; ++i) {
        if (observation.flow.distance_mm < 230) observation.flow.distance_mm += 2;
        assert(tick(f, &out) == 0);
    }
    assert(f->mission.phase == TAKEOFF_HOVER_LANDING);
    assert(f->hold.controller.core.vertical.ground_locked);
    observation.flight.accel_valid = 1;
    observation.flight.accel_raw_lsb[2] = 2048;
    landing_range(230);
}

static void descend_into_blind(Fixture *f)
{
    MissionStepOutput out;
    for (unsigned d = 230; d >= 82; d -= 2) {
        landing_range(d);
        const int reads = snapshot_count, sends = send_count;
        assert(tick(f, &out) == 0);
        assert(snapshot_count == reads + 1 && send_count == sends + 1);
        assert(f->app.normal_landing.state == FLIGHT_LANDING_DESCENT);
    }
    assert(f->app.normal_landing.descent_seen);
    landing_blind();
    assert(tick(f, &out) == 0);
    assert(f->app.normal_landing.state == FLIGHT_LANDING_BLIND_WAIT);
}

static void test_landing_heuristic_sequence(void)
{
    Fixture f;
    start_normal_landing(&f);
    descend_into_blind(&f);
    const uint16_t descent_rc = f.app.phase_throttle_rc;
    const uint64_t since = f.app.normal_landing.blind_since_us;
    MissionStepOutput out;
    for (unsigned i = 0; i < 149; ++i) {
        assert(tick(&f, &out) == 0);
        assert(sent[2] == descent_rc && channels_sent == 4);
        assert(f.app.normal_landing.state == FLIGHT_LANDING_BLIND_WAIT);
    }
    assert(f.now - since == 2980000);
    assert(tick(&f, &out) == 0);
    assert(f.now - since == FLIGHT_LANDING_BLIND_WAIT_US);
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RAMP);
    assert(sent[2] == descent_rc && channels_sent == 4);
    uint16_t previous = sent[2];
    uint64_t last_change = f.now;
    while (!f.app.normal_landing.stop_latched) {
        const int reads = snapshot_count, sends = send_count;
        assert(tick(&f, &out) == 0);
        assert(snapshot_count == reads + 1 && send_count == sends + 1);
        assert(channels_sent == 4 && !out.control.arm_valid);
        if (sent[2] != previous) {
            assert(f.now - last_change == 100000);
            assert(sent[2] == (previous > 1070 ? previous - 70 : 1000));
            previous = sent[2];
            last_change = f.now;
        }
    }
    assert(sent[2] == 1000 && !f.app.normal_landing.stop_sent);
    assert(tick(&f, &out) == 0);
    assert(sent[2] == 1000 && channels_sent == 5 && sent[4] == 2000);
    assert(f.app.normal_landing.stop_sent && f.app.flight_protection_latched);
    assert(f.mission.phase == TAKEOFF_HOVER_LANDING); /* Submission != actual ARM. */
    fc_armed = 0;
    fc_arm_stamp = f.app.normal_landing.stop_sent_us; /* Cached pre-stop observation. */
    assert(tick(&f, &out) == 0 && !f.app.normal_landing.disarmed_confirmed);
    assert(f.mission.phase == TAKEOFF_HOVER_LANDING);
    fc_arm_stamp = 0;
    assert(tick(&f, &out) == 0);
    assert(f.mission.phase == TAKEOFF_HOVER_DONE && out.state == MISSION_STATE_SUCCEEDED);
    assert(f.app.normal_landing.disarmed_confirmed && channels_sent == 5);
    /* Subsequent loss of snapshots cannot restart throttle/re-ARM. */
    snapshot_error = 1;
    const int sends = send_count;
    assert(tick(&f, &out) == -2 && send_count == sends + 1);
    assert(sent[2] == 1000 && channels_sent == 5 && sent[4] == 2000);
}

static void test_landing_heuristic_rejects_missing_evidence(void)
{
    for (unsigned bad = 0; bad < 9; ++bad) {
        Fixture f;
        start_normal_landing(&f);
        MissionStepOutput out;
        if (bad == 0) landing_blind(); /* No observed descent. */
        else descend_into_blind(&f);
        const uint16_t rc = f.app.phase_throttle_rc;
        if (bad == 1) observation.flight.accel_valid = 0;
        if (bad == 2) observation.flight.accel_raw_lsb[2] = 0; /* Free fall != stable. */
        if (bad == 3) observation.flight.gyro_rad_s[0] = .3f;
        if (bad == 4) frozen_imu_stamp = f.now;
        if (bad == 5) frozen_stamp = f.now;
        if (bad == 6) observation.flow.raw_distance_mm = 0; /* Not plateau. */
        for (unsigned i = 0; i < 152; ++i) {
            if (bad == 7) observation.flight.accel_raw_lsb[0] = i % 2 ? 80 : -80;
            if (bad == 8) observation.flight.roll_deg = i % 2 ? 3 : -3;
            (void)tick(&f, &out);
            assert(sent[2] > 1000 && channels_sent == 4);
            if (bad != 4) assert(sent[2] == rc); /* Posture recovery may override Z. */
            assert(!f.app.normal_landing.stop_latched);
        }
        assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_WAIT);
        assert(f.app.safety.recovery.state == (bad == 4 ?
            RECOVERY_STATE_ATTITUDE : RECOVERY_STATE_LANDING));
        assert(!f.app.safety.landing_retry_window);
        assert(f.app.flight_protection_latched);
    }
}

static void test_landing_retry_original_height(void)
{
    Fixture f;
    start_normal_landing(&f);
    descend_into_blind(&f);
    observation.flight.accel_valid = 0; /* End-of-3s failure. */
    MissionStepOutput out;
    for (unsigned i = 0; i < 151; ++i) assert(tick(&f, &out) == 0);
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_WAIT);
    const float reference = f.hold.controller.takeoff_clearance_m;
    const float ground = f.hold.controller.core.vertical.ground_m;
    assert(f.hold.controller.core.landing_active);
    observation.flight.accel_valid = 1;
    /* Recovery only after real range+flow becomes usable; no blind boost.
     * A synthetic restored stream is not a claim that flight can achieve it. */
    landing_range(130);
    for (unsigned i = 0; i < 20 &&
         f.app.normal_landing.state == FLIGHT_LANDING_RETRY_WAIT; ++i)
        assert(tick(&f, &out) == 0);
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_CLIMB);
    assert(f.hold.controller.takeoff_clearance_m == reference);
    assert(f.hold.controller.core.vertical.ground_m == ground);
    assert(fabsf(f.hold.controller.core.height_target_m - reference - .400f) < 1e-6f);
    assert(f.app.landing_requested && f.app.safety.landing_requested);
    assert(tick(&f, &out) == 0);
    assert(f.app.safety.recovery.state == RECOVERY_STATE_POSITION_HOLD);
    assert(f.app.safety.landing_retry_window && channels_sent == 4);
    for (unsigned i = 0; i < 250 &&
         f.app.normal_landing.state == FLIGHT_LANDING_RETRY_CLIMB; ++i) {
        if (observation.flow.distance_mm < 430)
            landing_range((unsigned)observation.flow.distance_mm + 2);
        assert(tick(&f, &out) == 0);
    }
    assert(f.app.normal_landing.state == FLIGHT_LANDING_DESCENT);
    assert(f.app.landing_hold_confirmed);
    assert(tick(&f, &out) == 0);
    assert(sent[2] == f.app.phase_throttle_rc && channels_sent == 4);
    assert(f.app.safety.recovery.state == RECOVERY_STATE_LANDING);
    assert(f.mission.phase == TAKEOFF_HOVER_LANDING);
}

static void wait_landing_ramp(Fixture *f)
{
    start_normal_landing(f);
    descend_into_blind(f);
    MissionStepOutput out;
    for (unsigned i = 0; i < 150; ++i) assert(tick(f, &out) == 0);
    assert(f->app.normal_landing.state == FLIGHT_LANDING_RAMP);
}

static void test_landing_send_failures_and_precedence(void)
{
    for (unsigned bad = 0; bad < 8; ++bad) {
        Fixture f;
        wait_landing_ramp(&f);
        MissionStepOutput out;
        const uint16_t before_rc = f.app.normal_landing.ramp_rc;
        const uint64_t before_us = f.app.normal_landing.ramp_sent_us;
        if (bad == 0) transport_error = 1;
        if (bad == 1) snapshot_error = 1;
        if (bad == 2) fc_arm_valid = 0;
        if (bad == 3) f.app.arm_input.mission_throttle_authorized = 0;
        if (bad == 4) assert(safety_runtime_report_impact(&f.app.safety,
            IMPACT_SOURCE_UNKNOWN_EXTERNAL) == 0);
        if (bad == 5) observation.flight.accel_raw_lsb[2] += 300;
        if (bad == 6) frozen_imu_stamp = f.now;
        if (bad == 7) f.app.arm_input.manual_stop = 1;
        const int sends = send_count;
        (void)tick(&f, &out);
        assert(send_count <= sends + 1);
        assert(!f.app.normal_landing.stop_latched);
        assert(f.app.normal_landing.ramp_rc == before_rc);
        assert(f.app.normal_landing.ramp_sent_us == before_us);
        assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_WAIT);
        assert(channels_sent == 4 && sent[2] > 1000);
        assert(f.app.flight_protection_latched);
    }
    /* Failure submitting the exact 1000 step does NOT authorize DISARM. */
    Fixture f;
    wait_landing_ramp(&f);
    MissionStepOutput out;
    while (f.app.normal_landing.ramp_rc > 1070) assert(tick(&f, &out) == 0);
    const uint16_t previous = f.app.normal_landing.ramp_rc;
    while (f.now + 20000 - f.app.normal_landing.ramp_sent_us < 100000)
        assert(tick(&f, &out) == 0);
    transport_error = 1;
    const int sends = send_count;
    assert(tick(&f, &out) == -6 && send_count == sends + 1);
    assert(sent[2] == 1000 && channels_sent == 4); /* Attempt, not successful. */
    assert(f.app.normal_landing.ramp_rc == previous);
    assert(!f.app.normal_landing.stop_latched && !f.app.normal_landing.stop_sent);
    transport_error = 0;
    assert(tick(&f, &out) == 0);
    assert(channels_sent == 4 && sent[2] == f.app.phase_throttle_rc);

    /* Once minimum IS submitted, failed DISARM remains latched and retries,
     * with no second send in the same tick and no return to powered descent. */
    wait_landing_ramp(&f);
    while (!f.app.normal_landing.stop_latched) assert(tick(&f, &out) == 0);
    transport_error = 1;
    const int stop_sends = send_count;
    assert(tick(&f, &out) == -6 && send_count == stop_sends + 1);
    assert(!f.app.normal_landing.stop_sent && channels_sent == 5 && sent[2] == 1000);
    transport_error = 0;
    assert(tick(&f, &out) == 0 && f.app.normal_landing.stop_sent);

    /* Existing >90deg/0.6s inversion stop retains priority; no exact90 case. */
    start_normal_landing(&f);
    descend_into_blind(&f);
    observation.flight.roll_deg = 100;
    for (unsigned i = 0; i < 33 && !f.app.inverted_fall_disarm_latched; ++i)
        (void)tick(&f, &out);
    assert(f.app.inverted_fall_disarm_latched && channels_sent == 5 && sent[2] == 1000);
    assert(f.app.inverted_fall_detector.stop_sent);
    assert(!f.app.normal_landing.stop_latched);
}

static void test_landing_retry_limits_and_reference(void)
{
    Fixture f;
    start_normal_landing(&f);
    MissionStepOutput out;
    /* A previously confirmed +0.2m step remains the destination plane.
     * This isolated setup changes estimator ground to test the retry API,
     * not to claim end-to-end terrain inference (covered by forward test). */
    f.hold.controller.core.vertical.ground_m = .2f;
    f.hold.controller.core.vertical.altitude_m += .2f;
    f.hold.controller.core.vertical.last_accepted_z_m += .2f;
    landing_blind(); /* Missing descent -> retry, never stop. */
    assert(tick(&f, &out) == 0);
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_WAIT);
    landing_range(230);
    for (unsigned i = 0; i < 15 &&
         f.app.normal_landing.state == FLIGHT_LANDING_RETRY_WAIT; ++i)
        assert(tick(&f, &out) == 0);
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_CLIMB);
    assert(fabsf(f.hold.controller.core.vertical.ground_m - .2f) < 1e-6f);
    assert(fabsf(f.hold.controller.core.height_target_m - .430f) < 1e-6f);
    assert(fabsf(f.hold.controller.takeoff_clearance_m - .030f) < 1e-6f);
    /* Target is original zero+400mm, NOT current altitude+400mm. */
    assert(fabsf(f.hold.controller.core.height_m - .430f) < .01f);
    assert(tick(&f, &out) == 0 && f.app.safety.landing_retry_window);
    f.hold.controller.core.horizontal.target.north += .1f;
    assert(tick(&f, &out) == 0);
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_BLOCKED);
    assert(!f.app.safety.landing_retry_window && channels_sent == 4);
    assert(sent[2] == f.app.phase_throttle_rc);

    start_normal_landing(&f);
    landing_blind();
    assert(tick(&f, &out) == 0);
    const uint64_t deadline = f.app.normal_landing.retry_since_us +
        f.app.normal_landing.config.retry_timeout_us;
    while (f.now < deadline) (void)tick(&f, &out);
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_BLOCKED);
    assert(!f.app.normal_landing.stop_latched && !f.app.safety.landing_retry_window);
    assert(sent[2] == f.app.phase_throttle_rc && channels_sent == 4);
}

static void test_landing_configuration_explicit(void)
{
    for (unsigned bad = 0; bad < 10; ++bad) {
        Fixture f;
        setup(&f);
        f.sensors.micolink_range_offset_mm = 60;
        f.sensors.micolink_min_raw_range_mm = 22;
        FlightLandingConfig c = landing_config();
        if (bad == 0) c.accel_one_g_lsb = 0;
        if (bad == 1) c.accel_change_lsb = NAN;
        if (bad == 2) c.stable_confirm_us = 3000001;
        if (bad == 3) c.max_sample_gap_us = 0;
        if (bad == 4) c.retry_timeout_us = 0;
        if (bad == 5) f.sensors.micolink_min_raw_range_mm = 20;
        if (bad == 6) f.sensors.micolink_range_offset_mm = 0;
        if (bad == 7) c.near_clearance_m = .05f;
        if (bad == 8) c.range_increase_tolerance_m = -1;
        if (bad == 9) c.accel_norm_tolerance_lsb = c.accel_one_g_lsb;
        assert(flight_app_configure_landing(&f.app, &c) == -1);
        assert(!f.app.normal_landing.config.enabled);
    }
}

static void test_landing_stability_deadline_not_early_success(void)
{
    Fixture f;
    start_normal_landing(&f);
    descend_into_blind(&f);
    MissionStepOutput out;
    const uint16_t fixed = f.app.phase_throttle_rc;
    for (unsigned i = 0; i < 150; ++i) {
        observation.flight.accel_raw_lsb[0] = i < 50 ? (i % 2 ? 80 : -80) : 0;
        assert(tick(&f, &out) == 0);
        assert(sent[2] == fixed && channels_sent == 4);
        if (i < 149)
            assert(f.app.normal_landing.state == FLIGHT_LANDING_BLIND_WAIT);
    }
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RAMP);
    start_normal_landing(&f);
    descend_into_blind(&f);
    for (unsigned i = 0; i < 150; ++i) {
        /* Stable early evidence cannot hide a disturbance AT the deadline. */
        if (i == 149) observation.flight.accel_raw_lsb[2] += 300;
        assert(tick(&f, &out) == 0);
        assert(channels_sent == 4 && sent[2] == f.app.phase_throttle_rc);
    }
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_WAIT);
    assert(!f.app.normal_landing.stop_latched);

    start_normal_landing(&f);
    for (unsigned d = 230; d >= 82; d -= 2) {
        landing_range(d);
        assert(tick(&f, &out) == 0);
    }
    for (unsigned i = 0; i < 25; ++i) assert(tick(&f, &out) == 0);
    landing_blind();
    assert(tick(&f, &out) == 0);
    assert(f.app.normal_landing.state == FLIGHT_LANDING_RETRY_WAIT);
    assert(!f.app.normal_landing.stop_latched); /* Old descent then hover is insufficient. */
}

static void test_completed_clock_sequence(void)
{
    Fixture f;
    setup(&f);
    completion_delta = 3000;
    source_delta = 1000; /* All control sources genuinely arrive AFTER entry. */
    start_and_climb(&f);
    wait_hover(&f);
    assert(f.app.runtime.step_timestamp_us == f.now + completion_delta);
    assert(f.app.step_timestamp_us == f.app.runtime.step_timestamp_us);
    assert(f.mission.last_step_us == f.app.step_timestamp_us);
    assert(f.app.last_sent_throttle_timestamp_us == f.app.step_timestamp_us);
    assert(f.app.safety.health.timestamp_us == f.app.step_timestamp_us);
    assert(f.app.safety.health.attitude.state == HEALTH_SOURCE_FRESH);
    assert(f.app.safety.health.attitude.age_us == completion_delta - source_delta);
    assert(f.app.safety.health.flow.age_us == completion_delta - source_delta);
    assert(f.app.takeoff_heading_valid && f.app.arm_feedback_confirmed);
    MissionStepOutput out;
    while (f.mission.phase != TAKEOFF_HOVER_LANDING) {
        const int reads = snapshot_count, sends = send_count;
        assert(tick(&f, &out) == 0);
        assert(snapshot_count == reads + 1 && send_count == sends + 1);
        assert(out.timestamp_us == f.now + completion_delta);
        assert(out.control.timestamp_us == f.now + completion_delta);
    }
    assert(tick(&f, &out) == 0 && channels_sent == 4);
    assert(sent[2] == f.app.hover_throttle_rc - 70);
}

static void test_acquisition_crosses_deadlines(void)
{
    Fixture f;
    MissionStepOutput out;
    setup(&f);
    start_blind(&f, 50000);
    launch_blind(&f, &out);
    assert(tick(&f, &out) == 0 && sent[2] == 1770);
    completion_delta = source_delta = 10000;
    const int reads = snapshot_count, sends = send_count;
    assert(tick(&f, &out) == -8);
    assert(snapshot_count == reads + 1 && send_count == sends + 1);
    assert(f.now - f.app.blind_takeoff_since_us == 40000); /* Entry before deadline. */
    assert(f.app.step_timestamp_us - f.app.blind_takeoff_since_us == 50000);
    assert(sent[2] == 1630 && channels_sent == 4 && out.request_landing);

    setup(&f);
    TakeoffHoverConfig c = config;
    c.takeoff_timeout_us = 50000;
    assert(takeoff_hover_mission_start(&f.mission, &f.app, &f.hold, &c) == 0);
    assert(tick(&f, &out) == 0 && sent[2] == 1000);
    assert(tick(&f, &out) == 0 && sent[2] == 1570);
    assert(tick(&f, &out) == 0);
    completion_delta = source_delta = 10000;
    assert(tick(&f, &out) == -8);
    assert(f.app.step_limit_violated && sent[2] == c.calibrated_hover_rc - 70);
    assert(channels_sent == 4 && f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);

    start_forward(&f, 0);
    assert(tick(&f, &out) == 0 && f.mission.forward_progress_m > 0);
    f.mission.forward_since_us = f.now + 25000 - f.mission.config.forward_timeout_us;
    completion_delta = source_delta = 5000;
    const float progress = f.mission.forward_progress_m;
    assert(tick(&f, &out) == -8);
    assert(f.app.step_limit_violated && f.app.horizontal_motion_cancelled);
    assert(f.mission.forward_progress_m == progress);
    assert(out.control.roll_target_rad == 0 && out.control.pitch_target_rad == 0);
    assert(sent[2] == f.app.phase_throttle_rc && channels_sent == 4);
    assert(f.hold.controller.core.horizontal.target.mode == HORIZONTAL_TARGET_VELOCITY);

    setup(&f);
    start_and_climb(&f);
    completion_delta = source_delta = 30000; /*20ms entry interval +30ms read >40ms gap. */
    assert(tick(&f, &out) == -8);
    assert(f.app.step_limit_violated && f.app.landing_requested);
    assert(sent[2] == config.calibrated_hover_rc - 70 && channels_sent == 4);
    assert(!f.app.inverted_fall_disarm_latched);
}

static void test_completion_does_not_forgive_bad_data(void)
{
    Fixture f;
    MissionStepOutput out;
    for (unsigned bad = 0; bad < 3; ++bad) {
        setup(&f);
        start_and_climb(&f);
        wait_hover(&f);
        const uint64_t previous = f.app.runtime.last_observation_us;
        const int before = send_count;
        if (bad == 0) {
            completion_delta = 3000;
            source_delta = 6000; /* Even AFTER completion: still future, not forgiven. */
        } else if (bad == 1) {
            completion_override = f.now + 19999; /* Before next call entry. */
        } else {
            f.now -= 30000; /* Next caller entry goes behind prior completed tick. */
            completion_delta = 30000; /* Later completion cannot hide caller rollback. */
        }
        assert(tick(&f, &out) != 0);
        assert(send_count == before && !out.control_valid);
        assert(f.app.landing_requested && !f.app.inverted_fall_disarm_latched);
        assert(f.app.flight_protection_latched && !f.app.normal_landing.stop_latched);
        if (bad) {
            assert(!f.app.runtime.step_timestamp_us);
            assert(f.app.runtime.last_observation_us == previous);
        }
    }
    setup(&f);
    start_and_climb(&f);
    wait_hover(&f);
    /* Good at entry (90ms old), stale at completion (110ms old). No mission
     * cadence guard here, so this checks source aging, not a gap side effect.
     * The adapter's looser limits must not bypass app health on forwarding. */
    f.now += 20000;
    frozen_imu_stamp = frozen_stamp = f.now - 90000;
    completion_delta = 20000;
    const HealthSourceInput link = {.timestamp_us = f.now + completion_delta,
                                    .observed = 1, .valid = 1};
    flight_app_set_msp_health(&f.app, &link);
    const int before = send_count;
    assert(flight_app_step(&f.app, f.now, &out) != 0);
    assert(f.app.safety.health.attitude.state == HEALTH_SOURCE_STALE);
    assert(f.app.safety.health.gyro.state == HEALTH_SOURCE_STALE);
    assert(send_count == before && !f.app.inverted_fall_disarm_latched);
}

static void test_completed_clock_landing_and_inversion(void)
{
    Fixture f;
    MissionStepOutput out;
    start_normal_landing(&f);
    descend_into_blind(&f);
    completion_delta = 3000;
    source_delta = 1000;
    const uint16_t fixed = f.app.phase_throttle_rc;
    for (unsigned i = 0; i < 150; ++i) {
        assert(tick(&f, &out) == 0);
        assert(sent[2] == fixed && channels_sent == 4);
        assert(f.app.normal_landing.state == (i < 149 ?
            FLIGHT_LANDING_BLIND_WAIT : FLIGHT_LANDING_RAMP));
    }
    const uint64_t first_ramp = f.app.normal_landing.ramp_sent_us;
    assert(first_ramp == f.now + completion_delta);
    for (unsigned i = 0; i < 5; ++i) {
        assert(tick(&f, &out) == 0);
        assert(sent[2] == (i < 4 ? fixed : fixed - 70));
    }
    assert(f.app.normal_landing.ramp_sent_us - first_ramp == 100000);
    for (unsigned i = 0; i < 80 && !f.app.normal_landing.stop_latched; ++i)
        assert(tick(&f, &out) == 0);
    assert(f.app.normal_landing.stop_latched && sent[2] == 1000 && channels_sent == 4);
    assert(tick(&f, &out) == 0 && channels_sent == 5 && sent[4] == 2000);
    assert(f.app.normal_landing.stop_sent_us == f.now + completion_delta);
    fc_armed = 0;
    assert(tick(&f, &out) == 0 && f.mission.phase == TAKEOFF_HOVER_DONE);

    setup(&f);
    start_and_climb(&f);
    completion_delta = 3000;
    source_delta = 1000;
    observation.flight.roll_deg = 110; /* No exact90deg boundary test. */
    for (unsigned i = 0; i < 31; ++i) assert(tick(&f, &out) != 0);
    assert(f.app.inverted_fall_disarm_latched && f.app.inverted_fall_detector.stop_sent);
    assert(channels_sent == 5 && sent[2] == 1000 && sent[4] == 2000);
    const uint64_t stop = f.app.inverted_fall_detector.stop_sent_us;
    assert(stop == f.now + completion_delta);
    assert(!f.app.inverted_fall_output.inspection_required);
    f.now = stop + INVERTED_FALL_INSPECTION_WAIT_US - completion_delta - 20000;
    assert(tick(&f, &out) != 0);
    assert(f.app.inverted_fall_output.inspection_required);
    assert(channels_sent == 5 && sent[2] == 1000);
}

static void assemble_program(Fixture *f, FirstStageProgram *p, int control)
{
    setup(f);
    f->sensors.started = 1;
    f->sensors.msp = &f->msp;
    f->sensors.control_gyro.enabled = 1;
    f->sensors.accel_enabled = 1;
    f->sensors.micolink_range_offset_mm = 60;
    f->sensors.micolink_min_raw_range_mm = 22;
    FirstStageConfig c = {.output = f->app.output_config,
        .arm = f->app.arm_controller.config, .safety = f->app.safety.config,
        .airborne = f->app.airborne_config, .mission = forward_config()};
    c.mission.blind_takeoff_timeout_us = 1000000;
    c.mission.takeoff_timeout_us = 6000000;
    c.mission.landing = landing_config();
    *p = (FirstStageProgram){0};
    assert(first_stage_program_init(p, &f->sensors, &f->msp, &c, control) == 0);
    assert(send_count == 0 && snapshot_count == 0);
    observation.flow.micolink = 1;
    landing_blind();
    observation.flight.accel_valid = 1;
    observation.flight.accel_raw_lsb[2] = 2048;
    fc_armed = 0;
}

static int program_tick(Fixture *f, FirstStageProgram *p,
    uint16_t takeover, uint16_t emergency, MissionStepOutput *out)
{
    f->now += 20000;
    const FirstStagePermission permission = {.timestamp_us = f->now,
        .valid = 1, .takeover_rc = takeover, .emergency_rc = emergency,
        .throttle_rc = 1000};
    const int reads = snapshot_count, sends = send_count;
    const int rc = first_stage_program_step(p, f->now, &permission, out);
    assert(snapshot_count == reads + 1 && send_count <= sends + 1);
    return rc;
}

static void test_first_stage_program_permissions(void)
{
    Fixture f;
    FirstStageProgram p;
    MissionStepOutput out;
    assemble_program(&f, &p, 0);
    for (unsigned i = 0; i < 10; ++i)
        assert(program_tick(&f, &p, i % 2 ? 1000 : 2000, 1000, &out) == 0);
    assert(!p.active && !send_count && !out.control_valid);
    assemble_program(&f, &p, 1);
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && !p.active);
    assert(program_tick(&f, &p, 2000, 2000, &out) == 0 && !p.active);
    assert(program_tick(&f, &p, 1000, 2000, &out) == 0 && !p.active);
    assert(program_tick(&f, &p, 2000, 1000, &out) == 0 && !p.active);
    fc_armed = 1; /* Starting an already airborne/armed process is forbidden. */
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && !p.active);
    fc_armed = 0;
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && !p.active);
    assert(program_tick(&f, &p, 2000, 1000, &out) == 0);
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && p.active);
    assert(send_count == 0); /* Admission itself is not an RC frame. */
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && sent[2] == 1000);
    fc_armed = 1;
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && sent[2] == 1000);
    assert(!p.app.flight_protection_latched);
    for (unsigned i = 0; i < 4; ++i)
        assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && sent[2] == 1000);
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && sent[2] == 1050);
    assert(p.app.flight_protection_latched);
    assert(program_tick(&f, &p, 2000, 1000, &out) < 0);
    assert(p.app.landing_requested && channels_sent == 4 && sent[2] == 1630);
    assert(!p.app.inverted_fall_disarm_latched);
    const int before = send_count;
    snapshot_error = -1;
    assert(program_tick(&f, &p, 1000, 1000, &out) < 0 && send_count == before);
    snapshot_error = 0;
    assert(program_tick(&f, &p, 1000, 1000, &out) < 0);
    assert(send_count == before + 1 && sent[2] == 1630 && channels_sent == 4);
    assert(p.mission.forward_progress_m == 0); /* Regrant never resumes task. */
}

static void test_first_stage_ramp_failure_and_manual_arm(void)
{
    Fixture f;
    FirstStageProgram p;
    MissionStepOutput out;
    assemble_program(&f, &p, 1);
    assert(program_tick(&f, &p, 2000, 1000, &out) == 0);
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && p.active);
    fc_armed = 1; /* Manual ARM while original ARM hold is not complete. */
    const int before = send_count;
    assert(program_tick(&f, &p, 2000, 1000, &out) < 0);
    assert(send_count == before); /* No ground DISARM overwrites receiver. */

    assemble_program(&f, &p, 1);
    assert(program_tick(&f, &p, 2000, 1000, &out) == 0);
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
    fc_armed = 1;
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
    const uint64_t stamp = p.app.takeoff_ramp_sent_us;
    for (unsigned i = 0; i < 4; ++i)
        assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
    transport_error = -1;
    assert(program_tick(&f, &p, 1000, 1000, &out) < 0);
    assert(p.app.takeoff_ramp_rc == 1000 &&
        p.app.takeoff_ramp_sent_us == stamp);
    assert(p.app.flight_protection_latched); /* Failed 1050 attempt protected. */
    transport_error = 0;
}

static void test_first_stage_program_complete_mission(void)
{
    Fixture f;
    FirstStageProgram p;
    MissionStepOutput out;
    assemble_program(&f, &p, 1);
    assert(program_tick(&f, &p, 2000, 1000, &out) == 0);
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && p.active);
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && sent[2] == 1000);
    fc_armed = 1;
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0 && sent[2] == 1000);
    for (unsigned level = 1050; level <= 1800; level += 50) {
        for (unsigned i = 0; i < 5; ++i)
            assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
        assert(sent[2] == (level > 1770 ? 1770 : level));
    }
    landing_range(82);
    for (unsigned i = 0; i < 280 && p.mission.phase != TAKEOFF_HOVER_FORWARD; ++i) {
        assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
        if (observation.flow.distance_mm < 410) landing_range(observation.flow.distance_mm + 2);
    }
    assert(p.mission.phase == TAKEOFF_HOVER_FORWARD);
    int crossed = 0;
    for (unsigned i = 0; i < 500 && p.mission.phase != TAKEOFF_HOVER_LANDING; ++i) {
        if (!crossed && p.mission.forward_progress_m > .35f) {
            landing_range(210); crossed = 1;
        }
        const float speed = fminf(.25f, fmaxf(-.25f,
            4 * (p.mission.expected_north_m - p.hold.controller.core.position_north_m)));
        observation.flow.flow_rate_y_rad_s = speed / (observation.flow.distance_mm * .001f);
        assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
    }
    assert(crossed && p.mission.phase == TAKEOFF_HOVER_LANDING);
    assert(p.mission.forward_progress_m == 1 && p.app.landing_hold_confirmed);
    assert(fabsf(p.hold.controller.core.height_target_m - .410f) < 1e-6f);
    observation.flow.flow_rate_y_rad_s = 0;
    for (unsigned distance = 210; distance >= 82; distance -= 2) {
        landing_range(distance);
        assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
    }
    landing_blind();
    for (unsigned i = 0; i < 230 && !p.app.normal_landing.stop_sent; ++i)
        assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
    assert(p.app.normal_landing.stop_sent && channels_sent == 5 && sent[2] == 1000);
    fc_armed = 0;
    assert(program_tick(&f, &p, 1000, 1000, &out) == 0);
    assert(p.mission.phase == TAKEOFF_HOVER_DONE && out.state == MISSION_STATE_SUCCEEDED);
}

/* Mission spin phase: hover dwell -> SPIN (intentional yaw maneuver with a
 * 90 dps gyro reading against a 20 dps stability policy -> the exemption
 * must keep the safety pipeline stable) -> full turn -> FORWARD -> ordinary
 * interrupt/landing path afterwards. */
static void spin_setup(Fixture *f, TakeoffHoverConfig *c, uint64_t spin_timeout)
{
    setup(f);
    f->app.safety.config.attitude_policy.max_abs_angle_deg = 15.0f;
    f->app.safety.config.attitude_policy.max_abs_rate_dps = 20.0f;
    position_hold_controller_reset(&f->hold.controller);
    assert(position_hold_controller_set_takeoff_reference(&f->hold.controller,
                                                           0.010f) == 0);
    observation.flow.raw_distance_mm = observation.flow.distance_mm = 20;
    observation.flow.range_valid = observation.flow.flow_valid = 0;
    *c = forward_config();
    c->blind_takeoff_timeout_us = 1000000;
    c->takeoff_timeout_us = 6000000;
    c->spin_rate_dps = 90.0f;
    c->spin_heading_tolerance_deg = 10.0f;
    c->spin_timeout_us = spin_timeout;
    assert(takeoff_hover_mission_start(&f->mission, &f->app, &f->hold, c) == 0);
    MissionStepOutput out;
    observation.flight.yaw_deg = 15; /* A ground-low tick is NOT takeoff heading. */
    assert(tick(f, &out) == 0 && sent[2] == 1000);
    assert(!f->app.takeoff_heading_sampled);
    observation.flight.yaw_deg = 20; /* launch heading, latched at 1770 */
    assert(tick(f, &out) == 0 && sent[2] == 1770);
    assert(f->app.takeoff_heading_sampled && f->app.takeoff_heading_valid);
    assert(f->app.takeoff_heading_deg == 20.0f);
    assert(tick(f, &out) == 0 && !f->hold.controller.core.active);
    observation.flow.raw_distance_mm = 22;
    observation.flow.distance_mm = 82;
    observation.flow.range_valid = observation.flow.flow_valid = 1;
    assert(tick(f, &out) == 0);
    assert(f->app.blind_takeoff_consumed);
    for (unsigned i = 0; i < 270 && f->mission.phase != TAKEOFF_HOVER_HOVERING;
         ++i) {
        if (observation.flow.distance_mm < 410) observation.flow.distance_mm += 2;
        assert(tick(f, &out) == 0);
    }
    wait_hover(f);
    while (f->mission.phase == TAKEOFF_HOVER_HOVERING) assert(tick(f, &out) == 0);
    assert(f->mission.phase == TAKEOFF_HOVER_SPIN);
}

static void test_spin_then_forward(void)
{
    Fixture f;
    TakeoffHoverConfig c;
    spin_setup(&f, &c, 10000000);
    MissionStepOutput out;
    float heading = 20.0f;
    int yaw_commanded_ticks = 0;
    for (unsigned i = 0; i < 400 && f.mission.phase == TAKEOFF_HOVER_SPIN; ++i) {
        heading += 1.8f; /* exactly the commanded +90 deg/s over 20 ms */
        if (heading >= 360.0f) heading -= 360.0f; /* MSP yaw wraps 0..360 */
        observation.flight.yaw_deg = heading;
        observation.flight.gyro_dps[2] = 90.0f; /* real spin above policy */
        assert(tick(&f, &out) == 0);
        /* Intentional maneuver: no instability takeover, no landing request. */
        assert(!f.app.landing_requested);
        assert(f.app.safety.recovery.state == RECOVERY_STATE_IDLE);
        /* The controller consumed and reported the commanded yaw rate. */
        if (f.hold.controller.yaw_rate_last_dps > 89.0f &&
            f.hold.controller.yaw_rate_last_dps < 91.0f) yaw_commanded_ticks++;
    }
    assert(yaw_commanded_ticks > 190); /* ~4s spin at 20 ms ticks */
    assert(f.mission.spin_accumulated_deg >= 360.0f);
    assert(f.mission.phase == TAKEOFF_HOVER_FORWARD);
    assert(f.hold.controller.yaw_rate_command_valid == 0);
    assert(f.app.horizontal_motion_active);
    /* Forward leg follows (its dynamics have dedicated tests); without mock
     * translation the tracking lag or deadline interrupts into landing. */
    for (unsigned i = 0; i < 1100 && f.mission.phase == TAKEOFF_HOVER_FORWARD; ++i) {
        const int rc = tick(&f, &out);
        assert(rc == 0 || f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
    }
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
    assert(f.app.landing_requested && out.request_landing);
    assert(f.hold.controller.yaw_rate_command_valid == 0);
}

static void test_spin_timeout_interrupts(void)
{
    Fixture f;
    TakeoffHoverConfig c;
    spin_setup(&f, &c, 400000); /* 0.4s: the drone never rotates */
    MissionStepOutput out;
    for (unsigned i = 0; i < 40 && f.mission.phase == TAKEOFF_HOVER_SPIN; ++i) {
        const int rc = tick(&f, &out);
        assert(rc == 0 || f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
    }
    assert(f.mission.phase == TAKEOFF_HOVER_INTERRUPTED);
    assert(f.app.landing_requested && out.request_landing);
    /* Interrupt cleared any pending yaw command: no stale spin rate. */
    assert(f.hold.controller.yaw_rate_command_valid == 0);
}

int main(void)
{
    test_first_stage_program_permissions();
    test_first_stage_ramp_failure_and_manual_arm();
    test_first_stage_program_complete_mission();
    test_completed_clock_sequence();
    test_acquisition_crosses_deadlines();
    test_completion_does_not_forgive_bad_data();
    test_completed_clock_landing_and_inversion();
    test_landing_heuristic_sequence();
    test_landing_heuristic_rejects_missing_evidence();
    test_landing_retry_original_height();
    test_landing_send_failures_and_precedence();
    test_landing_retry_limits_and_reference();
    test_landing_configuration_explicit();
    test_landing_stability_deadline_not_early_success();
    test_landing_blind_plateau_never_confirms_touchdown();
    test_forward_heading_ramp_and_destination();
    test_forward_cached_samples_and_timeout();
    test_forward_safety_cancels_same_tick();
    test_forward_configuration_and_lag();
    test_blind_launch_400mm_handoff();
    test_blind_configuration_is_explicit();
    test_blind_arm_permissions_and_timeout();
    test_blind_failures_keep_safety();
    test_unobserved_safety_descent();
    test_initial_1700_feedback_anchor();
    test_sequence();
    test_actual_arm_gate();
    test_spin_then_forward();
    test_spin_timeout_interrupts();
    test_blind_entry_wait_and_handoff();
    test_entry_wait_does_not_bypass_safety();
    test_safety_and_missing_observations();
    test_errors_keep_safety_alive();
    test_explicit_configuration();
    test_no_height_progress_timeout();
    test_step_terrain_keeps_takeoff_height();
    puts("application takeoff-height/settle/hover/landing sequencing PASS");
    return 0;
}
