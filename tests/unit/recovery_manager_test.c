#include "recovery_manager.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    RecoveryManager manager;
    RecoveryInput input = {0};
    RecoveryOutput output;
    recovery_manager_init(&manager);

    input.safety.level = SAFETY_LEVEL_NORMAL;
    input.safety.request_sensor_reacquire = 1;
    input.safety.request_flow_serial_reopen = 0;
    recovery_manager_step(&manager, &input, &output);
    input.safety.request_flow_serial_reopen = 1;
    input.flow_available = 0;
    recovery_manager_step(&manager, &input, &output);
    assert(output.state == RECOVERY_STATE_IDLE);
    assert(output.request_sensor_reacquire == 1);
    assert(output.request_flow_serial_reopen == 1);
    assert(output.pause_task == 0);

    recovery_manager_step(&manager, &input, &output);
    assert(output.request_flow_serial_reopen == 0);
    recovery_manager_step(&manager, &input, &output);
    assert(output.request_flow_serial_reopen == 0);
    input.safety.request_flow_serial_reopen = 0;
    recovery_manager_step(&manager, &input, &output);
    input.safety.request_flow_serial_reopen = 1;
    recovery_manager_step(&manager, &input, &output);
    assert(output.request_flow_serial_reopen == 1);
    input.safety.request_flow_serial_reopen = 0;
    recovery_manager_step(&manager, &input, &output);

    input.safety.level = SAFETY_LEVEL_TASK_WAIT;
    recovery_manager_step(&manager, &input, &output);
    assert(output.state == RECOVERY_STATE_SENSOR_REACQUIRE);
    assert(output.pause_task == 1);

    input.safety.level = SAFETY_LEVEL_NORMAL;
    input.safety.request_sensor_reacquire = 0;
    input.flow_available = 1;
    input.position_hold_available = 1;
    recovery_manager_step(&manager, &input, &output);
    assert(output.state == RECOVERY_STATE_POSITION_HOLD);
    assert(output.request_position_hold == 1);

    input.safety.level = SAFETY_LEVEL_ATTITUDE_RECOVERY;
    input.safety.request_attitude_recovery = 1;
    input.attitude_stable = 0;
    recovery_manager_step(&manager, &input, &output);
    assert(output.state == RECOVERY_STATE_ATTITUDE);
    assert(output.level_attitude == 1);
    assert(output.cancel_forward == 1);
    MissionStepOutput attitude_output = {0};
    recovery_output_apply(&output, &attitude_output);
    assert(attitude_output.request_attitude_recovery == 1);
    assert(attitude_output.cancel_forward == 1);

    output.control_valid = 1;
    output.control.valid = 1;
    output.control.roll_rate_rad_s = 0.25f;
    output.control.pitch_rate_rad_s = -0.10f;
    output.control.yaw_rate_rad_s = 0.0f;
    output.control.timestamp_us = 1234;
    recovery_output_apply(&output, &attitude_output);
    assert(attitude_output.control_valid == 1);
    assert(attitude_output.control.valid == 1);
    assert(attitude_output.control.roll_rate_rad_s == 0.25f);
    assert(attitude_output.control.pitch_rate_rad_s == -0.10f);
    assert(attitude_output.control.timestamp_us == 1234);

    input.attitude_stable = 1;
    input.flow_available = 0;
    input.position_hold_available = 0;
    input.safety.level = SAFETY_LEVEL_NORMAL;
    input.safety.request_attitude_recovery = 0;
    recovery_manager_step(&manager, &input, &output);
    assert(output.state == RECOVERY_STATE_SENSOR_REACQUIRE);
    assert(output.request_sensor_reacquire == 1);

    MissionStepOutput task_output = {0};
    task_output.control_valid = 1;
    task_output.control.valid = 1;
    recovery_output_apply(&output, &task_output);
    assert(task_output.control_valid == 0);
    assert(task_output.control.valid == 0);
    assert(task_output.request_sensor_reacquire == 1);

    output.request_position_hold = 1;
    output.request_landing = 1;
    task_output.control_valid = 1;
    task_output.control.valid = 1;
    recovery_output_apply(&output, &task_output);
    assert(task_output.request_position_hold == 1);
    assert(task_output.request_landing == 1);

    puts("recovery manager transitions PASS");
    return 0;
}
