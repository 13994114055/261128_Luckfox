#ifndef LUCKFOX_FLIGHT_APP_H
#define LUCKFOX_FLIGHT_APP_H

#include "flight_runtime.h"
#include "sensor_manager.h"
#include "miromsp/msp_control_output.h"

typedef struct {
    SensorManager *sensors;
    msp_client_t *msp;
    MspControlOutputConfig output_config;
    FlightRuntime runtime;
} FlightApp;

int flight_app_set_vision_provider(FlightApp *app, void *context, flight_vision_update_fn update);
int flight_app_set_target_vision_adapter(FlightApp *app, void *context, flight_vision_update_fn update);

/* Bind already-initialized hardware owners, a task, and explicit RC mapping.
 * This function does not open devices or change FC configuration. task may be
 * NULL for boot-time observation; install an observer before stepping then. */
int flight_app_init(FlightApp *app,
                    SensorManager *sensors,
                    msp_client_t *msp,
                    const MissionTask *task,
                    const MspControlOutputConfig *output_config);

int flight_app_step(FlightApp *app,
                    uint64_t now_us,
                    MissionStepOutput *output);

/* Install shared providers and final safety arbitration; no device is opened. */
int flight_app_set_policy(FlightApp *app, void *context,
                           flight_context_update_fn update_context,
                           flight_observe_fn observe,
                           flight_output_resolve_fn resolve_output);

#endif
