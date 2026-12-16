#include "flight_app.h"

#include <string.h>

/* Register the shared raw detector; device ownership remains with SensorManager. */
int flight_app_set_vision_provider(FlightApp *a, void *c, flight_vision_update_fn f)
{ return a ? flight_runtime_set_vision_provider(&a->runtime,c,f) : -1; }

/* Register associated/quality-checked search evidence as a separate stage. */
int flight_app_set_target_vision_adapter(FlightApp *a, void *c, flight_vision_update_fn f)
{ return a ? flight_runtime_set_target_vision_adapter(&a->runtime,c,f) : -1; }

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
    if (!app || !sensors || !msp || (task && !task->step) || !output_config)
        return -1;
    memset(app, 0, sizeof(*app));
    app->sensors = sensors;
    app->msp = msp;
    app->output_config = *output_config;
    app->runtime.sensor_context = sensors;
    app->runtime.read_snapshot = read_snapshot;
    if (task) app->runtime.task = *task;
    app->runtime.control_context = app;
    app->runtime.send_control = send_control;
    return 0;
}

/* Attach common monitoring and output arbitration without duplicating drivers,
 * FC safety, recovery or mission-specific controllers. */
int flight_app_set_policy(FlightApp *app, void *context,
                           flight_context_update_fn update,
                           flight_observe_fn observe,
                           flight_output_resolve_fn resolve)
{
    if (!app) return -1;
    return flight_runtime_set_policy(&app->runtime, context, update, observe, resolve);
}

/* Forward one tick; all actual output remains inside the shared runtime. */
int flight_app_step(FlightApp *app,
                    uint64_t now_us,
                    MissionStepOutput *output)
{
    if (!app) return -1;
    return flight_runtime_step(&app->runtime, now_us, output);
}
