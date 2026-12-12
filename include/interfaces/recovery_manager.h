#ifndef LUCKFOX_RECOVERY_MANAGER_H
#define LUCKFOX_RECOVERY_MANAGER_H

#include <stdint.h>

#include "safety_supervisor.h"
#include "mission_task.h"

typedef enum {
    RECOVERY_STATE_IDLE = 0,
    RECOVERY_STATE_SENSOR_REACQUIRE,
    RECOVERY_STATE_ATTITUDE,
    RECOVERY_STATE_POSITION_HOLD,
    RECOVERY_STATE_EXIT_CORRIDOR,
    RECOVERY_STATE_LANDING,
} RecoveryState;

typedef struct {
    SafetyDecision safety;
    uint8_t flow_available;
    uint8_t attitude_stable;
    uint8_t position_hold_available;
    uint8_t exit_complete;
} RecoveryInput;

typedef struct {
    RecoveryState state;
    uint8_t pause_task;
    uint8_t request_sensor_reacquire;
    uint8_t request_flow_serial_reopen;
    uint8_t cancel_forward;
    uint8_t level_attitude;
    uint8_t request_position_hold;
    uint8_t request_landing;
    ImpactSource impact_source;
    /* A recovery controller may provide the actual control intent for this
     * cycle. The state/request flags alone never imply hardware recovery. */
    uint8_t control_valid;
    ControlIntent control;
} RecoveryOutput;

typedef struct {
    RecoveryState state;
    uint8_t flow_serial_reopen_latched;
} RecoveryManager;

void recovery_manager_init(RecoveryManager *manager);
void recovery_manager_step(RecoveryManager *manager,
                           const RecoveryInput *input,
                           RecoveryOutput *output);

/* Apply only the generic safety override fields to a task output. This does
 * not generate MSP commands or implement the position-hold controller. */
void recovery_output_apply(const RecoveryOutput *recovery,
                           MissionStepOutput *task_output);

#endif
