#include "flight_app.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static SensorSnapshot mock_snapshot;
static uint16_t last_rc[16];
static int last_rc_count;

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
    return channel_count;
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
    return 0;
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
    assert(last_rc_count == 7);
}

int main(void)
{
    SensorManager sensors = {0};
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
        .include_aux3 = 1,
        .aux1_placeholder_us = 1500,
        .aux2_placeholder_us = 1500,
        .aux3_disarmed_us = 1000,
        .aux3_armed_us = 2000,
    };
    FlightApp app;
    assert(flight_app_init(&app, &sensors, &msp, &task,
                           &output_config) == 0);

    const FlightArmConfig arm_config = {
        .arm_hold_us = 1000,
        .throttle_low_us = 1000,
        .aux3_disarmed_us = 1000,
        .aux3_armed_us = 2000,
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

    const InvertedFallConfig fall_config = {
        .tilt_threshold_deg = 120.0f,
        .confirm_duration_us = 600000,
    };
    assert(flight_app_enable_inverted_fall(&app, &fall_config) == 0);

    mock_snapshot.camera.valid = 1;
    mock_snapshot.flow.flow_valid = 1;
    mock_snapshot.flow.range_valid = 1;
    mock_snapshot.flow.flow_quality = 80;
    mock_snapshot.flow.range_quality = 80;
    mock_snapshot.flight.attitude_valid = 1;
    mock_snapshot.flight.gyro_valid = 1;
    mock_snapshot.flight.accel_valid = 1;

    const FlightArmInput arm_input = {
        .sensors_ok = 1,
        .msp_ok = 1,
        .throttle_low = 1,
    };
    flight_app_set_arm_input(&app, &arm_input);

    /* A flipped attitude while armed on the ground must not trigger. */
    step_app(&app, 1000, 180.0f, 80);
    step_app(&app, 2000, 180.0f, 80);
    assert(!app.airborne);
    assert(last_rc[6] == 2000);
    assert(app.inverted_fall_output.state ==
           INVERTED_FALL_AIRBORNE_RECOVERABLE);

    /* A short range jump is a takeoff candidate, not confirmed airborne. */
    step_app(&app, 3000, 130.0f, 150);
    assert(last_rc[6] == 2000);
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
    step_app(&app, 140000, 130.0f, 150);
    assert(app.airborne);
    assert(app.safety.config.airborne);
    assert(app.inverted_fall_output.state == INVERTED_FALL_CANDIDATE);
    step_app(&app, 739999, 130.0f, 150);
    assert(last_rc[6] == 2000);
    step_app(&app, 740000, 130.0f, 150);
    assert(app.inverted_fall_disarm_latched == 1);
    assert(last_rc[3] == 1000 && last_rc[6] == 1000);

    /* Low range over a robot cannot clear airborne or the latched disarm. */
    flight_app_set_arm_input(&app, &arm_input);
    step_app(&app, 741000, 0.0f, 50);
    assert(app.arm_output.state == FLIGHT_ARM_DISARMED);
    assert(app.airborne);
    assert(last_rc[3] == 1000 && last_rc[6] == 1000);

    puts("FlightApp inverted-fall disarm integration PASS");
    return 0;
}
