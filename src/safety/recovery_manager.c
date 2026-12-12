#include "recovery_manager.h"

#include <string.h>

void recovery_manager_init(RecoveryManager *manager)
{
    if (!manager) return;
    memset(manager, 0, sizeof(*manager));
    manager->state = RECOVERY_STATE_IDLE;
}

void recovery_manager_step(RecoveryManager *manager,
                           const RecoveryInput *input,
                           RecoveryOutput *output)
{
    if (!manager || !input || !output) return;
    memset(output, 0, sizeof(*output));

    RecoveryState previous_state = manager->state;

    if (input->safety.request_attitude_recovery ||
        input->safety.level == SAFETY_LEVEL_ATTITUDE_RECOVERY) {
        manager->state = RECOVERY_STATE_ATTITUDE;
    } else if (input->safety.request_landing ||
               input->safety.level == SAFETY_LEVEL_EMERGENCY) {
        manager->state = RECOVERY_STATE_LANDING;
    } else if (input->safety.request_position_hold) {
        manager->state = RECOVERY_STATE_POSITION_HOLD;
    } else if (input->safety.level == SAFETY_LEVEL_TASK_WAIT) {
        manager->state = RECOVERY_STATE_SENSOR_REACQUIRE;
    } else if (input->safety.level == SAFETY_LEVEL_NORMAL &&
               manager->state == RECOVERY_STATE_SENSOR_REACQUIRE &&
               input->flow_available) {
        manager->state = input->position_hold_available ?
                         RECOVERY_STATE_POSITION_HOLD :
                         RECOVERY_STATE_IDLE;
    }

    if (manager->state == RECOVERY_STATE_ATTITUDE &&
        previous_state == RECOVERY_STATE_ATTITUDE &&
        input->attitude_stable) {
        manager->state = input->position_hold_available && input->flow_available ?
                         RECOVERY_STATE_POSITION_HOLD :
                         RECOVERY_STATE_SENSOR_REACQUIRE;
    } else if (manager->state == RECOVERY_STATE_SENSOR_REACQUIRE &&
               input->flow_available && input->position_hold_available) {
        manager->state = RECOVERY_STATE_POSITION_HOLD;
    }

    output->state = manager->state;
    output->impact_source = input->safety.impact_source;
    output->pause_task = manager->state != RECOVERY_STATE_IDLE;
    /* A NORMAL decision may still carry a background reacquire request
     * during a committed crossing. It must not turn into TASK_WAIT. */
    output->request_sensor_reacquire =
        (uint8_t)(input->safety.request_sensor_reacquire != 0 ||
                  manager->state == RECOVERY_STATE_SENSOR_REACQUIRE);
    output->request_flow_serial_reopen =
        (uint8_t)(input->safety.request_flow_serial_reopen &&
                  !manager->flow_serial_reopen_latched);
    manager->flow_serial_reopen_latched =
        (uint8_t)(input->safety.request_flow_serial_reopen != 0);
    output->cancel_forward = manager->state == RECOVERY_STATE_ATTITUDE ||
                             manager->state == RECOVERY_STATE_POSITION_HOLD ||
                             manager->state == RECOVERY_STATE_LANDING;
    output->level_attitude = manager->state == RECOVERY_STATE_ATTITUDE;
    output->request_position_hold =
        manager->state == RECOVERY_STATE_POSITION_HOLD;
    output->request_landing = manager->state == RECOVERY_STATE_LANDING;
}

void recovery_output_apply(const RecoveryOutput *recovery,
                           MissionStepOutput *task_output)
{
    if (!recovery || !task_output) return;

    task_output->request_attitude_recovery = recovery->level_attitude;
    task_output->request_sensor_reacquire = recovery->request_sensor_reacquire;
    task_output->request_flow_serial_reopen = recovery->request_flow_serial_reopen;
    task_output->cancel_forward = recovery->cancel_forward;
    if (recovery->request_position_hold)
        task_output->request_position_hold = 1;
    if (recovery->request_landing)
        task_output->request_landing = 1;

    if (recovery->control_valid && recovery->control.valid) {
        task_output->control = recovery->control;
        task_output->control_valid = 1;
    }

    if ((recovery->pause_task || recovery->cancel_forward) &&
        !(recovery->control_valid && recovery->control.valid)) {
        task_output->control_valid = 0;
        task_output->control.valid = 0;
    }
}
