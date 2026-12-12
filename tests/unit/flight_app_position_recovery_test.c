#include "flight_app.h"
#include "position_hold_task.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static SensorSnapshot mock_snapshot;
static uint16_t last_rc[16];
static int last_rc_count;
static int rc_send_calls;

int sensor_manager_snapshot(SensorManager *manager,
                            SensorSnapshot *snapshot,
                            uint64_t now_us)
{
    (void)manager;
    *snapshot = mock_snapshot;
    snapshot->timestamp_us = now_us;
    snapshot->flow.timestamp_us = now_us;
    snapshot->flow.range_timestamp_us = now_us;
    snapshot->flight.timestamp_us = now_us;
    snapshot->flight.attitude_timestamp_us = now_us;
    snapshot->flight.gyro_timestamp_us = now_us;
    snapshot->flight.arm_status_timestamp_us = now_us;
    snapshot->flight.arm_status_valid = 1;
    snapshot->flight.armed = 1;
    return 0;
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
    return channel_count;
}

static void step_app(FlightApp *app, uint64_t now_us)
{
    HealthSourceInput msp_health = {
        .timestamp_us = now_us,
        .observed = 1,
        .valid = 1,
    };
    flight_app_set_msp_health(app, &msp_health);
    MissionStepOutput output;
    assert(flight_app_step(app, now_us, &output) == 0);
    assert(output.control_valid && output.control.valid);
    assert(last_rc_count == 4); /* Flight output cannot reassert host ARM. */
}

int main(void)
{
    SensorManager sensors = {0};
    sensors.arm_feedback_enabled = 1;
    msp_client_t msp = {0};
    PositionHoldTask hold_task;
    position_hold_task_init(&hold_task);
    MissionTask task = position_hold_task_bind(&hold_task);

    MspControlOutputConfig output_config = {
        .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE,
        .angle_limit_rad = {0.5f, 0.5f}, /* Mock only. */
        .rc_min_us = 1000,
        .rc_mid_us = 1500,
        .rc_max_us = 2000,
        .rate_limit_rad_s = {4.0f, 4.0f, 4.0f},
        .include_throttle = 1,
        .thrust_min_n = 0.0f,
        .thrust_max_n = 2.8f, /* Mock only: enough RC margin for -70. */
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
        .arm_hold_us = 1,
        .throttle_low_us = 1000,
        .aux1_disarmed_us = 2000,
        .aux1_armed_us = 1000,
    };
    assert(flight_app_enable_arm(&app, &arm_config) == 0);
    const FlightArmInput arm_input = {
        .sensors_ok = 1,
        .msp_ok = 1,
        .throttle_low = 1,
        .mission_throttle_authorized = 1,
    };
    flight_app_set_arm_input(&app, &arm_input);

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
        .evidence_policy = {
            .flow_quality_min = 20,
            .range_quality_min = 20,
        },
        .attitude_policy = {
            .max_abs_angle_deg = 5.0f,
            .max_abs_rate_dps = 30.0f,
        },
    };
    assert(flight_app_enable_safety(&app, &safety_config) == 0);
    assert(flight_app_enable_position_hold_recovery(&app, &hold_task) == 0);
    assert(flight_app_enable_inverted_fall(&app) == 0);
    assert(flight_app_begin_takeoff(&app, 1500) == 0);
    flight_app_set_aircraft_state(&app, 1, 1);

    mock_snapshot.flow.flow_delta_us = 20000;
    mock_snapshot.flow.distance_mm = 1000;
    mock_snapshot.flow.flow_quality = 120;
    mock_snapshot.flow.range_quality = 255;
    mock_snapshot.flow.flow_valid = 1;
    mock_snapshot.flow.range_valid = 1;
    mock_snapshot.flight.attitude_valid = 1;
    mock_snapshot.flight.gyro_valid = 1;

    /* Establish a position-hold controller anchor before the impact. */
    step_app(&app, 1000000);
    assert(last_rc[2] == 1570);
    assert(flight_app_confirm_hover(&app) == -1); /* Not feedback output. */
    assert(flight_app_finish_takeoff(&app) == 0);
    assert(flight_app_confirm_hover(&app) == -1); /* Must send feedback first. */
    step_app(&app, 1020000);
    assert(app.safety.recovery.state == RECOVERY_STATE_IDLE);
    assert(flight_app_confirm_hover(&app) == 0);
    const uint16_t hover_rc = last_rc[2];
    assert(hover_rc > 1500 && hover_rc < 1570 && app.hover_throttle_rc == hover_rc);
    /* First feedback tick is slew-limited from +70, not old linear mapping. */

    mock_snapshot.flight.roll_deg = 10.0f;
    FlightImpactObservation impact_observation;
    assert(flight_app_report_impact_event(
               &app, 1, 1, 7, 3, 1, IMPACT_SOURCE_UNKNOWN_EXTERNAL,
               &impact_observation) == 0);
    assert(impact_observation == FLIGHT_IMPACT_OBSERVATION_NEW_LATCH);
    /* A repeated event from the same FC latch must not start a second
     * recovery request before the next safety tick. */
    assert(flight_app_report_impact_event(
               &app, 1, 1, 7, 3, 1, IMPACT_SOURCE_UNKNOWN_EXTERNAL,
               &impact_observation) == 0);
    assert(impact_observation == FLIGHT_IMPACT_OBSERVATION_DUPLICATE);
    step_app(&app, 1040000);
    assert(app.safety.recovery.state == RECOVERY_STATE_ATTITUDE);
    assert(app.safety.recovery.control_valid);
    assert(app.safety.recovery.control.thrust_valid);
    assert(app.safety.recovery.control.roll_pitch_mode == CONTROL_ROLL_PITCH_ANGLE);
    /* Level is an absolute zero target even while measured roll is +10deg. */
    assert(app.safety.recovery.control.roll_target_rad == 0.0f);
    assert(last_rc[0] == output_config.rc_mid_us);
    assert(app.safety.recovery.impact_source ==
           IMPACT_SOURCE_UNKNOWN_EXTERNAL);

    /* Once attitude is back inside the stability window, keep applying the
     * same position-hold controller instead of dropping the recovery output. */
    mock_snapshot.flight.roll_deg = 0.0f;
    step_app(&app, 1060000);
    assert(app.safety.recovery.state == RECOVERY_STATE_POSITION_HOLD);
    assert(app.safety.recovery.request_position_hold);
    assert(app.safety.recovery.control_valid);
    assert(app.safety.recovery.control.thrust_valid);
    assert(last_rc[2] > output_config.throttle_min_us);

    /* LANDING no longer discards the SAME admitted position-hold output.
     * Only Z's transport value changes; no second descent PID is enabled. */
    FlightArmInput revoked = arm_input;
    revoked.mission_throttle_authorized = 0;
    flight_app_set_arm_input(&app, &revoked);
    step_app(&app, 1080000);
    assert(app.phase_throttle_rc == hover_rc - 70);
    assert(flight_app_finish_takeoff(&app) == -1);
    assert(flight_app_confirm_hover(&app) == -1);
    assert(app.safety.recovery.state == RECOVERY_STATE_LANDING);
    assert(last_rc[2] == hover_rc - 70);
    assert(!hold_task.controller.core.landing_active);
    MspRcCommand raw;
    MspControlOutputConfig four_channels = app.output_config;
    four_channels.include_arm_aux1 = 0;
    assert(msp_control_output_encode(&app.safety.recovery.control,
                                     &four_channels, &raw) == 0);
    assert(last_rc[0] == raw.channels[0] && last_rc[1] == raw.channels[1] &&
           last_rc[3] == raw.channels[3]);

    const uint16_t before_climb = raw.channels[2];
    assert(position_hold_controller_set_height_target(&hold_task.controller,
                                                       1.2f) == 0);
    step_app(&app, 1100000);
    assert(msp_control_output_encode(&app.safety.recovery.control,
                                     &four_channels, &raw) == 0);
    assert(raw.channels[2] > before_climb); /* Height loop wants to climb. */
    assert(last_rc[2] == hover_rc - 70); /* Fixed RC wins, not new Z minus70. */
    flight_app_request_landing(&app); /* Idempotent, never subtract twice. */
    step_app(&app, 1120000);
    assert(last_rc[2] == hover_rc - 70);

    /* First recover attitude if needed: -70 must not override recovery Z. */
    mock_snapshot.flight.roll_deg = 10.0f;
    step_app(&app, 1130000);
    assert(app.safety.recovery.state == RECOVERY_STATE_ATTITUDE);
    assert(msp_control_output_encode(&app.safety.recovery.control,
                                     &four_channels, &raw) == 0);
    assert(last_rc[2] > hover_rc - 70 && last_rc[2] <= raw.channels[2]);
    /* Recovery feedback still respects the anchored output slew. */
    assert(last_rc[2] != hover_rc - 70);
    mock_snapshot.flight.roll_deg = 0.0f;
    step_app(&app, 1132000);
    step_app(&app, 1134000);
    assert(app.safety.recovery.state == RECOVERY_STATE_LANDING);
    assert(last_rc[2] == hover_rc - 70);

    /* Bad current sensors cannot be hidden by a valid saved RC baseline. */
    mock_snapshot.flight.attitude_valid = 0;
    MissionStepOutput failed_output;
    int sends_before = rc_send_calls;
    assert(flight_app_step(&app, 1140000, &failed_output) == -3);
    assert(failed_output.request_landing && !app.runtime.control_sent);
    assert(rc_send_calls == sends_before);
    assert(flight_app_confirm_hover(&app) == -1);
    mock_snapshot.flight.attitude_valid = 1;
    step_app(&app, 1160000);
    assert(last_rc[2] == hover_rc - 70);

    /* A later moving XY target is not a license to land while flying away. */
    assert(position_hold_controller_set_horizontal_target(&hold_task.controller,
        (HorizontalTarget){.mode = HORIZONTAL_TARGET_VELOCITY,
                           .north = 0.2f}) == 0);
    sends_before = rc_send_calls;
    assert(flight_app_step(&app, 1180000, &failed_output) == 0);
    assert(rc_send_calls == sends_before + 1 && failed_output.request_landing);
    assert(last_rc[2] == hover_rc - 70 && last_rc_count == 4);
    assert(last_rc[0] == 1500 && last_rc[1] == 1500 && last_rc[3] == 1500);
    assert(!failed_output.request_position_hold); /* No moving XY forwarding. */
    sends_before = rc_send_calls;

    /* No confirmed hover baseline: preserve request-only behavior. */
    FlightApp unqualified;
    assert(flight_app_init(&unqualified, &sensors, &msp, &task,
                           &output_config) == 0);
    assert(flight_app_enable_safety(&unqualified, &safety_config) == 0);
    assert(flight_app_enable_position_hold_recovery(&unqualified, &hold_task) == 0);
    flight_app_set_aircraft_state(&unqualified, 1, 1);
    flight_app_request_landing(&unqualified);
    assert(!unqualified.phase_throttle_valid);
    assert(flight_app_step(&unqualified, 1200000, &failed_output) == -7);
    assert(rc_send_calls == sends_before);

    /* The fixed landing RC never blocks the sole host airborne stop rule,
     * even while the task cannot control at this obviously inverted angle. */
    mock_snapshot.flight.roll_deg = 110.0f;
    assert(flight_app_step(&app, 1220000, &failed_output) == -3);
    assert(!app.inverted_fall_disarm_latched);
    assert(flight_app_step(&app, 1820000, &failed_output) == -3);
    assert(app.inverted_fall_disarm_latched);
    assert(last_rc_count == 5 && last_rc[2] == 1000 && last_rc[4] == 2000);

    puts("FlightApp position recovery and fixed RC takeoff/landing PASS");
    return 0;
}
