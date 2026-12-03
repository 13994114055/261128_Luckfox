#ifndef LUCKFOX_MISSION_TASK_H
#define LUCKFOX_MISSION_TASK_H

#include <stdint.h>

#include "flight_interfaces.h"

typedef enum {
    MISSION_STATE_IDLE = 0,
    MISSION_STATE_RUNNING,
    MISSION_STATE_SUCCEEDED,
    MISSION_STATE_FAILED,
    MISSION_STATE_ABORTED,
} MissionState;

/* A task-specific timeout action after a sensor-reacquisition window. The
 * enum describes intent only; RecoveryManager owns the actual control. */
typedef enum {
    MISSION_FALLBACK_WAIT_REACQUIRE = 0,
    MISSION_FALLBACK_EXIT_CORRIDOR,
    MISSION_FALLBACK_HOLD_AIRBORNE,
    MISSION_FALLBACK_LAND,
} MissionFallbackAction;

typedef struct {
    uint64_t max_wait_us;
    MissionFallbackAction on_timeout;
    uint8_t allow_forward_commit;
    uint8_t requires_position_estimate;
} MissionFallbackPolicy;

typedef struct {
    uint64_t timestamp_us;
    MissionState state;
    int fault_code;
    uint8_t control_valid;
    uint8_t request_position_hold;
    uint8_t request_landing;
    uint8_t request_attitude_recovery;
    uint8_t request_sensor_reacquire;
    uint8_t request_flow_serial_reopen;
    uint8_t cancel_forward;
    /* Set by an application task once forward transit is committed. */
    uint8_t committed_segment;
    /* Optional event from a task-local high-rate impact detector. */
    uint8_t impact_detected;
    ControlIntent control;
} MissionStepOutput;

typedef int (*mission_task_step_fn)(void *context,
                                    const SensorSnapshot *snapshot,
                                    uint64_t now_us,
                                    MissionStepOutput *output);

/* A task owns only its own algorithm state. Hardware remains behind
 * SensorManager, and the caller remains responsible for sending output. */
typedef struct {
    const char *name;
    void *context;
    mission_task_step_fn step;
    /* Optional task-owned policy. A NULL policy means the supervisor must
     * use an explicit system default rather than inventing task semantics. */
    const MissionFallbackPolicy *fallback_policy;
} MissionTask;

void mission_step_output_reset(MissionStepOutput *output, uint64_t now_us);

/* Dispatch one task tick. This wrapper never opens devices or sends MSP. */
int mission_task_step(const MissionTask *task,
                      const SensorSnapshot *snapshot,
                      uint64_t now_us,
                      MissionStepOutput *output);

#endif
