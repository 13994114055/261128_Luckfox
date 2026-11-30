#include "flight_app.h"

#include <string.h>

static int read_snapshot(void *context, SensorSnapshot *snapshot,
                         uint64_t now_us)
{
    return sensor_manager_snapshot((SensorManager *)context, snapshot, now_us);
}

static int send_control(void *context, const ControlIntent *control)
{
    FlightApp *app = context;
    return msp_control_output_send(app->msp, control, &app->output_config);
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
    if (!app) return -1;
    return flight_runtime_step(&app->runtime, now_us, output);
}
