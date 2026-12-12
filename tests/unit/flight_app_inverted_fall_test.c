#include "flight_app.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static SensorSnapshot mock_snapshot;
static uint16_t last_rc[16];
static int last_rc_count;
static int rc_send_calls;
static int task_rc;
static int snapshot_rc;
static int send_rc;
static int emit_disarm;
static int emit_low_throttle;
static int suppress_control;

int sensor_manager_snapshot(SensorManager *manager,
                            SensorSnapshot *snapshot,
                            uint64_t now_us)
{
    (void)manager;
    *snapshot = mock_snapshot;
    snapshot->timestamp_us = now_us;
    snapshot->camera.timestamp_us = now_us;
    snapshot->flow.timestamp_us = now_us;
    snapshot->flow.range_timestamp_us = now_us;
    snapshot->flight.attitude_timestamp_us = now_us;
    snapshot->flight.gyro_timestamp_us = now_us;
    snapshot->flight.accel_timestamp_us = now_us;
    snapshot->flight.arm_status_timestamp_us = now_us;
    snapshot->flight.arm_status_valid = 1;
    snapshot->flight.armed = 1;
    return snapshot_rc;
}

int sensor_manager_reopen_flow_serial(SensorManager *manager)
{
    (void)manager;
    return 0;
}

int msp_client_send_rc(msp_client_t *client, const uint16_t *channels,
                       int channel_count)
{
    (void)client;
    assert(channel_count >= 1 && channel_count <= 16);
    memcpy(last_rc, channels, (size_t)channel_count * sizeof(channels[0]));
    last_rc_count = channel_count;
    ++rc_send_calls;
    return send_rc ? send_rc : channel_count;
}

static int task_step(void *context, const SensorSnapshot *snapshot,
                     uint64_t now_us, MissionStepOutput *output)
{
    (void)context;
    assert(snapshot->timestamp_us == now_us);
    output->state = MISSION_STATE_RUNNING;
    output->control_valid = 1;
    output->control.timestamp_us = now_us;
    output->control.valid = 1;
    output->control.throttle_us = emit_low_throttle ? 1000 : 1430;
    output->control.throttle_us_valid = 1;
    output->control.arm_valid = (uint8_t)emit_disarm;
    output->control.arm = 0;
    if (suppress_control) output->control_valid = 0;
    return task_rc;
}

/* Explicit synthetic safety control, solely to test the application boundary.
 * This is NOT a new recovery controller or a proposed flight throttle. */
static int replace_failed_task(void *context, const SensorSnapshot *snapshot,
                                uint64_t now_us, MissionStepOutput *output)
{
    (void)context;
    assert(snapshot->timestamp_us == now_us);
    assert(output->state == MISSION_STATE_FAILED);
    assert(output->fault_code == task_rc);
    assert(!output->control_valid && !output->control.valid);
    output->control = (ControlIntent){
        .timestamp_us = now_us,
        .valid = 1,
        .throttle_us_valid = 1,
        .throttle_us = 1410,
    };
    output->control_valid = 1;
    return 0;
}

static int failed_safety(void *context, const SensorSnapshot *snapshot,
                          uint64_t now_us, MissionStepOutput *output)
{
    (void)context;
    (void)snapshot;
    (void)now_us;
    (void)output;
    return -1;
}

static void step_app(FlightApp *app, uint64_t now_us, float roll_deg,
                     int32_t distance_mm)
{
    mock_snapshot.flight.roll_deg = roll_deg;
    mock_snapshot.flight.pitch_deg = 0.0f;
    mock_snapshot.flow.distance_mm = distance_mm;
    HealthSourceInput msp_health = {
        .timestamp_us = now_us,
        .observed = 1,
        .valid = 1,
    };
    flight_app_set_msp_health(app, &msp_health);

    MissionStepOutput output;
    int rc = flight_app_step(app, now_us, &output);
    if (rc != 0) fprintf(stderr, "flight_app_step rc=%d at %llu control=%u safety=%d arm_valid=%u\n", rc,
                          (unsigned long long)now_us, output.control_valid,
                          app->safety.recovery.state, app->arm_output.arm_valid);
    assert(rc == 0);
    assert(last_rc_count == (app->inverted_fall_disarm_latched ? 5 :
                            app->airborne ? 4 : 5));
}

int main(void)
{
    SensorManager sensors = {0};
    sensors.arm_feedback_enabled = 1;
    msp_client_t msp = {0};
    MissionTask task = {
        .name = "mock",
        .step = task_step,
    };
    MspControlOutputConfig output_config = {
        .rc_min_us = 1000,
        .rc_mid_us = 1500,
        .rc_max_us = 2000,
        .rate_limit_rad_s = {4.0f, 4.0f, 4.0f},
        .include_throttle = 1,
        .thrust_min_n = 0.0f,
        .thrust_max_n = 20.0f,
        .throttle_min_us = 1000,
        .throttle_max_us = 2000,
        .include_arm_aux1 = 1,
        .aux1_disarmed_us = 2000,
        .aux1_armed_us = 1000,
    };
    FlightApp app;
    assert(flight_app_init(&app, &sensors, &msp, &task,
                           &output_config) == 0);

    const FlightArmConfig arm_config = {
        .arm_hold_us = 1000,
        .throttle_low_us = 1000,
        .aux1_disarmed_us = 2000,
        .aux1_armed_us = 1000,
    };
    assert(flight_app_enable_arm(&app, &arm_config) == 0);

    const SafetyRuntimeConfig safety_config = {
        .health_policy = {
            .camera = {.max_age_us = 100000},
            .flow = {.max_age_us = 100000},
            .range = {.max_age_us = 100000},
            .attitude = {.max_age_us = 100000},
            .gyro = {.max_age_us = 100000},
            .accel = {.max_age_us = 100000},
            .msp = {.max_age_us = 100000},
        },
        .evidence_policy = {.flow_quality_min = 20,
                            .range_quality_min = 20},
        .attitude_policy = {.max_abs_angle_deg = 180.0f,
                            .max_abs_rate_dps = 10000.0f},
    };
    assert(flight_app_enable_safety(&app, &safety_config) == 0);

    const AirborneConfig airborne_config = {
        .range_threshold_mm = 100,
        .confirm_sample_count = 5,
        .max_sample_gap_us = 40000,
    };
    assert(flight_app_enable_airborne_detection(&app, &airborne_config) == 0);

    assert(flight_app_enable_inverted_fall(&app) == 0);
    assert(flight_app_begin_takeoff(&app, 50) == -1); /* No unsigned wrap. */
    assert(flight_app_begin_takeoff(&app, 1070) == -1); /* Would hit minimum. */
    assert(flight_app_begin_takeoff(&app, 1950) == -1); /* Would exceed max. */
    assert(flight_app_begin_takeoff(&app, 1500) == 0); /* Synthetic RC only. */
    assert(flight_app_finish_takeoff(&app) == -1); /* Not yet airborne. */
    assert(flight_app_confirm_hover(&app) == -1);

    mock_snapshot.camera.valid = 1;
    mock_snapshot.flow.flow_valid = 1;
    mock_snapshot.flow.range_valid = 1;
    mock_snapshot.flow.flow_quality = 80;
    mock_snapshot.flow.range_quality = 80;
    mock_snapshot.flight.attitude_valid = 1;
    mock_snapshot.flight.gyro_valid = 1;
    mock_snapshot.flight.accel_valid = 1;

    FlightArmInput arm_input = {
        .sensors_ok = 1,
        .msp_ok = 1,
        .throttle_low = 1,
        .mission_throttle_authorized = 0,
    };
    flight_app_set_arm_input(&app, &arm_input);

    /* A flipped attitude while armed on the ground must not trigger. */
    step_app(&app, 1000, 180.0f, 80);
    assert(last_rc[2] == 1000); /* Permission cannot pass throttle pre-ARM. */
    step_app(&app, 2000, 180.0f, 80);
    assert(!app.airborne);
    assert(last_rc[4] == 1000);
    assert(last_rc[2] == 1000); /* Ground throttle remains locked. */
    assert(app.inverted_fall_output.state ==
           INVERTED_FALL_AIRBORNE_RECOVERABLE);

    /* A short range jump is a takeoff candidate, not confirmed airborne. */
    step_app(&app, 3000, 130.0f, 150);
    assert(last_rc[4] == 1000);
    assert(!app.airborne);
    step_app(&app, 20000, 130.0f, 80);
    assert(!app.airborne);
    assert(app.airborne_output.state == AIRBORNE_GROUND);

    /* Only a continuous usable >100 mm range confirms takeoff. */
    step_app(&app, 30000, 130.0f, 150);
    mock_snapshot.flow.range_quality = 10;
    step_app(&app, 50000, 130.0f, 150);
    assert(!app.airborne);
    assert(app.airborne_output.state == AIRBORNE_GROUND);
    mock_snapshot.flow.range_quality = 80;
    step_app(&app, 60000, 130.0f, 150);
    step_app(&app, 80000, 130.0f, 150);
    step_app(&app, 100000, 130.0f, 150);
    step_app(&app, 120000, 130.0f, 150);
    assert(!app.airborne);
    arm_input.mission_throttle_authorized = 1;
    flight_app_set_arm_input(&app, &arm_input);
    step_app(&app, 140000, 130.0f, 150);
    assert(last_rc[2] == 1570); /* Authorized takeoff, not 1430+70. */
    assert(app.airborne);
    assert(app.safety.config.airborne);
    assert(app.inverted_fall_output.state == INVERTED_FALL_CANDIDATE);
    step_app(&app, 739999, 130.0f, 150);
    assert(last_rc_count == 4);
    assert(last_rc[2] == 1570); /* Fixed baseline, never accumulates +70. */
    step_app(&app, 740000, 130.0f, 150);
    assert(app.inverted_fall_disarm_latched == 1);
    assert(last_rc[2] == 1000 && last_rc[4] == 2000);
    assert(flight_app_finish_takeoff(&app) == -1);
    assert(flight_app_begin_takeoff(&app, 1500) == -1);

    /* Low range over a robot cannot clear airborne or the latched disarm. */
    flight_app_set_arm_input(&app, &arm_input);
    step_app(&app, 741000, 0.0f, 50);
    assert(app.inverted_fall_disarm_latched);
    assert(app.airborne);
    assert(last_rc[2] == 1000 && last_rc[4] == 2000);

    /* Wait is from the first successful stop send, never reset by retries.
     * Re-read CURRENT posture, and never re-arm after inspection becomes due. */
    assert(app.inverted_fall_detector.stop_sent_us == 740000);
    step_app(&app, 5740000, 160.0f, 50);
    assert(!app.inverted_fall_output.inspection_required);
    step_app(&app, 6740000, 160.0f, 50);
    assert(app.inverted_fall_output.inspection_required);
    assert(app.inverted_fall_output.attitude_usable);
    assert(app.inverted_fall_output.currently_inverted);
    step_app(&app, 6760000, 0.0f, 50);
    assert(app.inverted_fall_output.inspection_required);
    assert(!app.inverted_fall_output.currently_inverted);
    assert(last_rc[4] == 2000);
    assert(flight_app_enable_inverted_fall(&app) == -1);
    assert(flight_app_enable_arm(&app, &arm_config) == -1);

    /* A task error still reaches the real safety/airborne/inversion path. */
    task_rc = -19;
    mock_snapshot.flight.roll_deg = 130.0f;
    HealthSourceInput msp_health = {
        .timestamp_us = 6780000, .observed = 1, .valid = 1,
    };
    flight_app_set_msp_health(&app, &msp_health);
    MissionStepOutput failed_output;
    int sends_before = rc_send_calls;
    assert(flight_app_step(&app, 6780000, &failed_output) == -3);
    assert(app.safety.health.timestamp_us == 6780000);
    assert(app.inverted_fall_disarm_latched);
    assert(!app.runtime.control_sent);
    assert(rc_send_calls == sends_before + 1);
    assert(last_rc[2] == 1000 && last_rc[4] == 2000);

    /* A continuously failing task cannot prevent a NEW inverted-fall latch. */
    FlightApp failed_guard_app;
    assert(flight_app_init(&failed_guard_app, &sensors, &msp, &task,
                           &output_config) == 0);
    assert(flight_app_enable_arm(&failed_guard_app, &arm_config) == 0);
    assert(flight_app_enable_safety(&failed_guard_app, &safety_config) == 0);
    assert(flight_app_enable_inverted_fall(&failed_guard_app) == 0);
    flight_app_set_aircraft_state(&failed_guard_app, 1, 0);
    flight_app_set_arm_input(&failed_guard_app, &arm_input);
    msp_health.timestamp_us = 900000;
    flight_app_set_msp_health(&failed_guard_app, &msp_health);
    assert(flight_app_step(&failed_guard_app, 900000, &failed_output) == -3);
    assert(!failed_guard_app.inverted_fall_disarm_latched);
    assert(failed_guard_app.inverted_fall_output.state == INVERTED_FALL_CANDIDATE);
    assert(failed_output.request_landing);
    assert(failed_guard_app.safety.recovery.request_landing);
    sends_before = rc_send_calls;
    assert(flight_app_step(&failed_guard_app, 1000000, &failed_output) == -3);
    assert(rc_send_calls == sends_before); /* Fault alone cannot stop motors. */
    send_rc = -1;
    msp_health.timestamp_us = 1500000;
    flight_app_set_msp_health(&failed_guard_app, &msp_health);
    assert(flight_app_step(&failed_guard_app, 1500000, &failed_output) == -3);
    assert(failed_guard_app.inverted_fall_disarm_latched);
    assert(last_rc[2] == 1000 && last_rc[4] == 2000);
    assert(!failed_guard_app.inverted_fall_detector.stop_sent);
    send_rc = 0;
    assert(flight_app_step(&failed_guard_app, 1520000, &failed_output) == -3);
    assert(failed_guard_app.inverted_fall_detector.stop_sent_us == 1520000);

    /* A fresh app: after ARM gating, a sent safety replacement must NOT be
     * followed by the legacy error-path low throttle and DISARM frame. */
    FlightApp replacement_app;
    assert(flight_app_init(&replacement_app, &sensors, &msp, &task,
                           &output_config) == 0);
    assert(flight_app_enable_arm(&replacement_app, &arm_config) == 0);
    assert(flight_app_enable_safety(&replacement_app, &safety_config) == 0);
    flight_app_set_arm_input(&replacement_app, &arm_input);
    replacement_app.runtime.safety_apply = replace_failed_task;
    mock_snapshot.flight.roll_deg = 0.0f;
    assert(flight_app_step(&replacement_app, 800000, &failed_output) == -3);
    sends_before = rc_send_calls;
    arm_input.mission_throttle_authorized = 1;
    flight_app_set_arm_input(&replacement_app, &arm_input);
    assert(flight_app_step(&replacement_app, 801000, &failed_output) == -3);
    assert(replacement_app.runtime.control_sent);
    assert(failed_output.state == MISSION_STATE_FAILED);
    assert(failed_output.fault_code == -19);
    assert(rc_send_calls == sends_before + 1);
    assert(last_rc[2] == 1410 && last_rc[4] == 1000);

    /* Once flight is authorized, an application stop is a landing request.
     * Only receiver-owned kill or confirmed inversion may stop in the air. */
    FlightArmInput stop_input = arm_input;
    stop_input.manual_stop = 1;
    flight_app_set_arm_input(&replacement_app, &stop_input);
    assert(flight_app_step(&replacement_app, 802000, &failed_output) == -3);
    assert(last_rc_count == 4 && last_rc[2] == 1410);
    assert(failed_output.request_landing);
    assert(replacement_app.flight_protection_latched);

    /* No valid replacement: report the fault, request landing, but never
     * substitute low throttle, DISARM or a cached previous control. */
    replacement_app.runtime.safety_apply = NULL;
    sends_before = rc_send_calls;
    assert(flight_app_step(&replacement_app, 803000, &failed_output) == -3);
    assert(!replacement_app.runtime.control_sent);
    assert(rc_send_calls == sends_before);
    assert(failed_output.request_landing);

    task_rc = 0;
    snapshot_rc = -1;
    assert(flight_app_step(&replacement_app, 804000, &failed_output) == -2);
    assert(rc_send_calls == sends_before && failed_output.request_landing);
    snapshot_rc = 0;
    suppress_control = 1;
    assert(flight_app_step(&replacement_app, 805000, &failed_output) == -7);
    assert(rc_send_calls == sends_before && failed_output.request_landing);
    suppress_control = 0;
    emit_disarm = 1;
    assert(flight_app_step(&replacement_app, 806000, &failed_output) == -6);
    assert(rc_send_calls == sends_before);
    emit_disarm = 0;
    emit_low_throttle = 1;
    assert(flight_app_step(&replacement_app, 807000, &failed_output) == -6);
    assert(rc_send_calls == sends_before);
    emit_low_throttle = 0;

    /* Health failure / revoked permission cannot re-enter ground ARM policy. */
    FlightArmInput bad_input = {0};
    flight_app_set_arm_input(&replacement_app, &bad_input);
    flight_app_set_aircraft_state(&replacement_app, 1, 0);
    flight_app_set_aircraft_state(&replacement_app, 0, 0);
    assert(replacement_app.airborne && replacement_app.flight_protection_latched);
    assert(flight_app_enable_arm(&replacement_app, &arm_config) == -1);
    assert(flight_app_step(&replacement_app, 808000, &failed_output) == 0);
    assert(last_rc_count == 4 && last_rc[2] == 1430);
    assert(failed_output.request_landing);

    sends_before = rc_send_calls;
    replacement_app.runtime.safety_apply = failed_safety;
    assert(flight_app_step(&replacement_app, 809000, &failed_output) == -4);
    assert(rc_send_calls == sends_before && failed_output.request_landing);
    replacement_app.runtime.safety_apply = NULL;
    send_rc = -1;
    assert(flight_app_step(&replacement_app, 810000, &failed_output) == -6);
    assert(rc_send_calls == sends_before + 1); /* No second low/DISARM retry. */
    assert(last_rc_count == 4 && last_rc[2] == 1430);
    send_rc = 0;

    /* Failure in generic safety cannot prevent fresh-attitude flip stopping. */
    FlightApp bad_safety_flip;
    assert(flight_app_init(&bad_safety_flip, &sensors, &msp, &task,
                           &output_config) == 0);
    assert(flight_app_enable_arm(&bad_safety_flip, &arm_config) == 0);
    assert(flight_app_enable_safety(&bad_safety_flip, &safety_config) == 0);
    assert(flight_app_enable_inverted_fall(&bad_safety_flip) == 0);
    flight_app_set_aircraft_state(&bad_safety_flip, 1, 0);
    bad_safety_flip.runtime.safety_apply = failed_safety;
    mock_snapshot.flight.roll_deg = 110.0f;
    sends_before = rc_send_calls;
    assert(flight_app_step(&bad_safety_flip, 2000000, &failed_output) == -4);
    assert(!bad_safety_flip.inverted_fall_disarm_latched);
    assert(rc_send_calls == sends_before);
    assert(flight_app_step(&bad_safety_flip, 2600000, &failed_output) == -4);
    assert(bad_safety_flip.inverted_fall_disarm_latched);
    assert(rc_send_calls == sends_before + 1);
    assert(last_rc_count == 5 && last_rc[4] == 2000);

    /* Inspection timer still expires with unknown current posture. */
    failed_guard_app.inverted_fall_output.attitude_usable = 1;
    snapshot_rc = -1;
    assert(flight_app_step(&failed_guard_app, 7520000, &failed_output) == -2);
    assert(failed_guard_app.inverted_fall_output.inspection_required);
    assert(!failed_guard_app.inverted_fall_output.attitude_usable);
    assert(last_rc_count == 5 && last_rc[4] == 2000);
    snapshot_rc = 0;

    puts("FlightApp airborne no-stop policy, inversion exception and 6s inspection PASS");
    return 0;
}
