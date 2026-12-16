#ifndef LUCKFOX_FLIGHT_RUNTIME_H
#define LUCKFOX_FLIGHT_RUNTIME_H

#include <stdint.h>

#include "mission_task.h"

typedef int (*flight_snapshot_read_fn)(void *context,
                                       SensorSnapshot *snapshot,
                                       uint64_t now_us);
typedef int (*flight_control_send_fn)(void *context,
                                      const ControlIntent *control);
/* Attach public mission state and vision produced from the shared camera. */
typedef int (*flight_context_update_fn)(void *context, SensorSnapshot *snapshot,
                                        uint64_t now_us);
/* Always runs before the selected task, including executor and safety tasks. */
typedef int (*flight_observe_fn)(void *context, SensorSnapshot *snapshot, uint64_t now_us);
typedef int (*flight_vision_update_fn)(void *context, SensorSnapshot *snapshot, uint64_t now_us);
typedef uint64_t (*flight_time_read_fn)(void *context);
/* Public control/health/recovery arbitration has final authority. Invalid output
 * suppresses sending. Failure never falls back to an unarbitrated task intent. */
typedef int (*flight_output_resolve_fn)(void *context, const SensorSnapshot *snapshot,
                                        const MissionStepOutput *request, uint64_t now_us,
                                        ControlIntent *resolved);

typedef struct {
    void *sensor_context;
    flight_snapshot_read_fn read_snapshot;
    MissionTask task;
    void *control_context;
    flight_control_send_fn send_control;
    void *policy_context;
    flight_context_update_fn update_context;
    flight_observe_fn observe;
    flight_output_resolve_fn resolve_output;
    void *vision_context, *adapter_context;
    flight_vision_update_fn update_vision, update_target_vision;
    void *clock_context;
    flight_time_read_fn read_clock;
} FlightRuntime;

/* Separate data-only stages: raw pixels first, associated search evidence next. */
int flight_runtime_set_vision_provider(FlightRuntime *runtime, void *context, flight_vision_update_fn update);
int flight_runtime_set_target_vision_adapter(FlightRuntime *runtime, void *context, flight_vision_update_fn update);
int flight_runtime_set_clock(FlightRuntime *, void *, flight_time_read_fn);

/* Bind optional shared hooks; structures must be zero-initialized by callers. */
int flight_runtime_set_policy(FlightRuntime *runtime, void *context,
                               flight_context_update_fn update_context,
                               flight_observe_fn observe,
                               flight_output_resolve_fn resolve_output);

/* One deterministic application tick. The runtime owns sequencing only:
 * sensor drivers and the MSP output adapter remain behind callbacks. */
int flight_runtime_step(FlightRuntime *runtime,
                        uint64_t now_us,
                        MissionStepOutput *output);

#endif
