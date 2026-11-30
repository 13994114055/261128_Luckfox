#ifndef LUCKFOX_POSITION_HOLD_ADAPTER_H
#define LUCKFOX_POSITION_HOLD_ADAPTER_H

#include "flight_interfaces.h"
#include "drone_position_hold_core.h"

/* Luckfox-facing wrapper around the proven drone position-hold controller.
 * The wrapper owns only data conversion and output conversion; the control
 * equations remain in drone_position_hold_core.c. */
typedef struct {
    PositionHold core;
    int initialized;
} PositionHoldController;

void position_hold_controller_reset(PositionHoldController *controller);

/* Return 0 when an output was produced, -1 when sensor freshness/validity
 * prevents safe control output. now_us is the common snapshot clock. */
int position_hold_controller_step(PositionHoldController *controller,
                                  const SensorSnapshot *snapshot,
                                  uint64_t now_us,
                                  ControlIntent *intent);

/* Request the core's latched landing/recovery path. */
void position_hold_controller_request_landing(PositionHoldController *controller,
                                              uint64_t now_us,
                                              const char *reason);

const PositionHold *position_hold_controller_state(
    const PositionHoldController *controller);

#endif
