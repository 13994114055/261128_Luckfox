#ifndef LUCKFOX_POSITION_HOLD_TASK_H
#define LUCKFOX_POSITION_HOLD_TASK_H

#include "mission_task.h"
#include "../control/position_hold/position_hold_adapter.h"

/* A MissionTask wrapper for the existing position-hold controller. The task
 * owns controller state; sensor acquisition and MSP transmission stay in the
 * normal FlightRuntime callbacks. */
typedef struct PositionHoldTask {
    PositionHoldController controller;
    /* Application opt-in, consumed once by the first successful control tick.
     * Does not change active-controller fault/degradation policy. */
    uint8_t wait_for_entry;
} PositionHoldTask;

void position_hold_task_init(PositionHoldTask *task);

/* Only before first entry. Wait with no control until existing combined Z/XY
 * admission succeeds. Default callers retain legacy immediate entry/errors.
 * No IO, PID/reset, ARM or blind-zone launch command is generated. */
int position_hold_task_wait_for_entry(PositionHoldTask *task);

/* Return a task descriptor whose context points to task. The caller must keep
 * task alive for as long as FlightRuntime uses the returned descriptor. */
MissionTask position_hold_task_bind(PositionHoldTask *task);

int position_hold_task_step(void *context,
                            const SensorSnapshot *snapshot,
                            uint64_t now_us,
                            MissionStepOutput *output);

#endif
