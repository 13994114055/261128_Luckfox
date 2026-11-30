#ifndef LUCKFOX_FLIGHT_RUNTIME_H
#define LUCKFOX_FLIGHT_RUNTIME_H

#include <stdint.h>

#include "mission_task.h"

typedef int (*flight_snapshot_read_fn)(void *context,
                                       SensorSnapshot *snapshot,
                                       uint64_t now_us);
typedef int (*flight_control_send_fn)(void *context,
                                      const ControlIntent *control);

typedef struct {
    void *sensor_context;
    flight_snapshot_read_fn read_snapshot;
    MissionTask task;
    void *control_context;
    flight_control_send_fn send_control;
} FlightRuntime;

/* One deterministic application tick. The runtime owns sequencing only:
 * sensor drivers and the MSP output adapter remain behind callbacks. */
int flight_runtime_step(FlightRuntime *runtime,
                        uint64_t now_us,
                        MissionStepOutput *output);

#endif
