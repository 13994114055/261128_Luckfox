#include "position_hold_task.h"

#include <string.h>

void position_hold_task_init(PositionHoldTask *task)
{
    if (!task) return;
    memset(task, 0, sizeof(*task));
    position_hold_controller_reset(&task->controller);
}

int position_hold_task_wait_for_entry(PositionHoldTask *task)
{
    if (!task || task->controller.initialized || task->controller.core.active ||
        task->controller.core.range_fault || task->controller.core.landing_active ||
        task->controller.core.landed) return -1;
    task->wait_for_entry = 1;
    return 0;
}

MissionTask position_hold_task_bind(PositionHoldTask *task)
{
    MissionTask mission = {
        .name = "position_hold",
        .context = task,
        .step = task ? position_hold_task_step : NULL,
        .capabilities = task ? MISSION_TASK_CAPABILITY_POSITION_HOLD : 0,
        .fallback_policy = NULL,
    };
    return mission;
}

int position_hold_task_step(void *context,
                            const SensorSnapshot *snapshot,
                            uint64_t now_us,
                            MissionStepOutput *output)
{
    PositionHoldTask *task = context;
    if (!task || !snapshot || !output) return -1;

    if (task->wait_for_entry && !task->controller.core.active &&
        !position_hold_controller_entry_ready(snapshot, now_us)) {
        output->state = MISSION_STATE_IDLE;
        output->waiting_for_position_entry = 1;
        output->control_valid = 0;
        memset(&output->control, 0, sizeof(output->control));
        return 0;
    }

    ControlIntent control;
    if (position_hold_controller_step(&task->controller, snapshot, now_us,
                                     &control) != 0) {
        output->state = MISSION_STATE_FAILED;
        output->fault_code = -1;
        return -2;
    }

    task->wait_for_entry = 0;

    output->state = MISSION_STATE_RUNNING;
    output->control_valid = 1;
    output->request_position_hold = 1;
    /* Report the consumed intentional yaw maneuver (dps) for the safety
     * layer's yaw-axis stability exemption; zero when none was commanded. */
    output->commanded_yaw_rate_dps = task->controller.yaw_rate_last_dps;
    output->control = control;
    return 0;
}
