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

/* Bind already-initialized hardware owners, a task, and explicit RC mapping.
 * This function does not open devices or change FC configuration. */
int flight_app_init(FlightApp *app,
                    SensorManager *sensors,
                    msp_client_t *msp,
                    const MissionTask *task,
                    const MspControlOutputConfig *output_config);

int flight_app_step(FlightApp *app,
                    uint64_t now_us,
                    MissionStepOutput *output);

#endif
