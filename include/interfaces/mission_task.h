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

typedef struct {
    uint64_t timestamp_us;
    MissionState state;
    int fault_code;
    uint8_t control_valid;
    uint8_t request_position_hold;
    uint8_t request_landing;
    ControlIntent control;
    TargetSearchMotion search_motion;
    MidtermAssessmentReport assessment;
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
} MissionTask;

void mission_step_output_reset(MissionStepOutput *output, uint64_t now_us);

/* Dispatch one task tick. This wrapper never opens devices or sends MSP. */
int mission_task_step(const MissionTask *task,
                      const SensorSnapshot *snapshot,
                      uint64_t now_us,
                      MissionStepOutput *output);

#endif
