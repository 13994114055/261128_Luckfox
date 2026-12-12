#ifndef LUCKFOX_FLIGHT_RUNTIME_H
#define LUCKFOX_FLIGHT_RUNTIME_H

#include <stdint.h>

#include "mission_task.h"

typedef int (*flight_snapshot_read_fn)(void *context,
                                       SensorSnapshot *snapshot,
                                       uint64_t now_us);
typedef int (*flight_control_send_fn)(void *context,
                                      const ControlIntent *control);
typedef int (*flight_safety_apply_fn)(void *context,
                                      const SensorSnapshot *snapshot,
                                      uint64_t now_us,
                                      MissionStepOutput *output);

typedef struct {
    void *sensor_context;
    flight_snapshot_read_fn read_snapshot;
    MissionTask task;
    void *safety_context;
    flight_safety_apply_fn safety_apply;
    void *control_context;
    flight_control_send_fn send_control;
    /* Reset at the beginning of every tick; set only after send_control
     * returns success. A task error can coexist with a safety-authored send.
     * This is host transport acceptance, not FC execution/ARM feedback. */
    uint8_t control_sent;
    /* Valid observation clock of this tick (0 on read/clock failure), plus
     * monotonic watermark retained across failures. Source stamps stay intact. */
    uint64_t step_timestamp_us, last_observation_us;
} FlightRuntime;

/* One deterministic application tick. The runtime owns sequencing only:
 * sensor drivers and the MSP output adapter remain behind callbacks.
 * Task callback failure discards its control, marks failure and still runs
 * safety on the acquired snapshot. Only safety may supply replacement control.
 * Returns -3 for task failure even if that replacement was sent; callers must
 * check control_sent before appending any error-path control. Read failure
 * cannot invoke safety with a fabricated snapshot. No fallback is invented.
 * now_us is call entry. Task/safety use completed_timestamp_us when nonzero,
 * otherwise entry for nonblocking/injected providers. Completion before entry,
 * entry before the previous observation or nonadvancing observation returns
 * -2 without task/safety/send; never clamp/relabel a source timestamp. */
int flight_runtime_step(FlightRuntime *runtime,
                        uint64_t now_us,
                        MissionStepOutput *output);

#endif
