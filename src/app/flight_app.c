#include "flight_app.h"

#include <string.h>

static int read_snapshot(void *context, SensorSnapshot *snapshot,
                         uint64_t now_us)
{
    return sensor_manager_snapshot((SensorManager *)context, snapshot, now_us);
}

static int send_control_with_arm_output(FlightApp *app,
                                        const ControlIntent *control,
                                        const FlightArmOutput *arm_output)
{
    ControlIntent merged = *control;
    if (app->arm_enabled) {
        FlightArmOutput effective = *arm_output;
        if (app->inverted_fall_disarm_latched) {
            effective.arm = 0;
            effective.arm_valid = 1;
            effective.throttle_us = app->arm_controller.config.throttle_low_us;
        }
        if (flight_arm_apply_output(&effective, &merged) != 0) return -1;
    }
    return msp_control_output_send(app->msp, &merged, &app->output_config);
}

static int apply_safety(void *context,
                        const SensorSnapshot *snapshot,
                        uint64_t now_us,
                        MissionStepOutput *task_output)
{
    FlightApp *app = context;
    if (!app || !snapshot || !task_output) return -1;

    int rc = safety_runtime_apply(&app->safety, snapshot, now_us,
                                  task_output);
    if (rc != 0) return rc;

    if (app->airborne_detection_enabled) {
        const HealthSourceObservation *range = &app->safety.health.range;
        const AirborneInput input = {
            .range_mm = snapshot->flow.distance_mm,
            .range_timestamp_us = snapshot->flow.range_timestamp_us,
            .range_usable = (uint8_t)(snapshot->flow.range_valid &&
                range->state == HEALTH_SOURCE_FRESH &&
                range->quality_valid &&
                range->quality >=
                    app->safety.config.evidence_policy.range_quality_min),
        };
        if (airborne_detector_step(&app->airborne_detector,
                                   &app->airborne_config, &input, now_us,
                                   &app->airborne_output) != 0)
            return -4;
        if (app->airborne_output.airborne && !app->airborne) {
            app->airborne = 1;
            safety_runtime_set_aircraft_state(
                &app->safety, 1,
                app->safety.config.position_hold_available);
        }
    }

    if (app->inverted_fall_enabled) {
        const InvertedFallInput input = {
            .roll_deg = snapshot->flight.roll_deg,
            .pitch_deg = snapshot->flight.pitch_deg,
            .attitude_valid = (uint8_t)(
                app->safety.health.attitude.state == HEALTH_SOURCE_FRESH &&
                snapshot->flight.attitude_valid),
            .flight_active = app->airborne,
        };
        if (inverted_fall_detector_step(&app->inverted_fall_detector,
                                        &app->inverted_fall_config,
                                        &input, now_us,
                                        &app->inverted_fall_output) != 0)
            return -2;
        if (app->inverted_fall_output.request_disarm)
            app->inverted_fall_disarm_latched = 1;
    }
    return 0;
}

static int send_control(void *context, const ControlIntent *control)
{
    FlightApp *app = context;
    return send_control_with_arm_output(app, control, &app->arm_output);
}

static int send_safe_control(FlightApp *app)
{
    ControlIntent safe = {0};
    FlightArmOutput disarmed = app->arm_output;
    safe.valid = 1;
    disarmed.arm = 0;
    disarmed.throttle_us = app->arm_controller.config.throttle_low_us;
    disarmed.arm_valid = 1;
    return send_control_with_arm_output(app, &safe, &disarmed);
}

static int reopen_sensor_flow_serial(void *context)
{
    return sensor_manager_reopen_flow_serial((SensorManager *)context);
}

int flight_app_init(FlightApp *app,
                    SensorManager *sensors,
                    msp_client_t *msp,
                    const MissionTask *task,
                    const MspControlOutputConfig *output_config)
{
    if (!app || !sensors || !msp || !task || !task->step || !output_config)
        return -1;
    memset(app, 0, sizeof(*app));
    app->sensors = sensors;
    app->msp = msp;
    app->output_config = *output_config;
    app->runtime.sensor_context = sensors;
    app->runtime.read_snapshot = read_snapshot;
    app->runtime.task = *task;
    app->runtime.control_context = app;
    app->runtime.send_control = send_control;
    return 0;
}

int flight_app_step(FlightApp *app,
                    uint64_t now_us,
                    MissionStepOutput *output)
{
    if (!app || !output) return -1;

    if (app->inverted_fall_disarm_latched)
        app->arm_input.manual_stop = 1;

    if (app->arm_enabled &&
        flight_arm_step(&app->arm_controller, &app->arm_input, now_us,
                        &app->arm_output) != 0)
        return -2;

    int rc = flight_runtime_step(&app->runtime, now_us, output);
    if (app->arm_enabled && (rc != 0 || !output->control_valid)) {
        int safe_rc = send_safe_control(app);
        if (rc == 0 && safe_rc != 0) rc = -6;
    }
    return rc;
}

int flight_app_enable_arm(FlightApp *app,
                          const FlightArmConfig *config)
{
    if (!app || !config || !app->output_config.include_throttle ||
        !app->output_config.include_aux3)
        return -1;
    if (flight_arm_init(&app->arm_controller, config) != 0) return -1;
    app->arm_input = (FlightArmInput){0};
    app->arm_output = (FlightArmOutput){0};
    app->arm_enabled = 1;
    return 0;
}

void flight_app_set_arm_input(FlightApp *app,
                              const FlightArmInput *input)
{
    if (!app || !input) return;
    app->arm_input = *input;
}

void flight_app_set_flow_serial_reopen(FlightApp *app,
                                 int (*reopen_flow_serial)(void *context),
                                 void *context)
{
    if (!app) return;
    app->reopen_flow_serial = reopen_flow_serial;
    app->flow_serial_reopen_context = context;
}

void flight_app_bind_sensor_flow_serial_reopen(FlightApp *app)
{
    if (!app) return;
    flight_app_set_flow_serial_reopen(app, reopen_sensor_flow_serial, app->sensors);
}

int flight_app_apply_recovery(FlightApp *app,
                              const RecoveryOutput *recovery)
{
    if (!app || !recovery) return -1;
    if (!recovery->request_flow_serial_reopen) return 0;
    if (!app->reopen_flow_serial) return -2;
    return app->reopen_flow_serial(app->flow_serial_reopen_context);
}

int flight_app_enable_safety(FlightApp *app,
                             const SafetyRuntimeConfig *config)
{
    if (!app || !config) return -1;
    if (safety_runtime_init(&app->safety, config) != 0) return -1;
    app->safety_enabled = 1;
    app->runtime.safety_context = app;
    app->runtime.safety_apply = apply_safety;
    return 0;
}

void flight_app_set_msp_health(FlightApp *app,
                               const HealthSourceInput *msp_health)
{
    if (!app) return;
    safety_runtime_set_msp_health(&app->safety, msp_health);
}

void flight_app_set_aircraft_state(FlightApp *app,
                                   uint8_t airborne,
                                   uint8_t position_hold_available)
{
    if (!app) return;
    app->airborne = (uint8_t)(airborne != 0);
    if (app->airborne_detection_enabled && !app->airborne)
        airborne_detector_init(&app->airborne_detector);
    safety_runtime_set_aircraft_state(&app->safety, airborne,
                                      position_hold_available);
}

const RecoveryOutput *flight_app_recovery_output(const FlightApp *app)
{
    return app ? &app->safety.recovery : NULL;
}

int flight_app_enable_airborne_detection(FlightApp *app,
                                         const AirborneConfig *config)
{
    if (!app || !config || !app->safety_enabled ||
        config->range_threshold_mm <= 0 || config->confirm_sample_count == 0 ||
        config->max_sample_gap_us == 0)
        return -1;
    airborne_detector_init(&app->airborne_detector);
    app->airborne_config = *config;
    app->airborne_output = (AirborneOutput){0};
    app->airborne = 0;
    app->airborne_detection_enabled = 1;
    safety_runtime_set_aircraft_state(
        &app->safety, 0, app->safety.config.position_hold_available);
    return 0;
}

int flight_app_enable_inverted_fall(FlightApp *app,
                                    const InvertedFallConfig *config)
{
    if (!app || !config || !app->safety_enabled || !app->arm_enabled ||
        !app->output_config.include_throttle ||
        !app->output_config.include_aux3)
        return -1;
    inverted_fall_detector_init(&app->inverted_fall_detector);
    app->inverted_fall_config = *config;
    app->inverted_fall_output = (InvertedFallOutput){0};
    app->inverted_fall_disarm_latched = 0;
    app->inverted_fall_enabled = 1;
    return 0;
}
