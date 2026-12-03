#include "flight_arm.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    const FlightArmConfig config = {
        .arm_hold_us = 1000000,
        .throttle_low_us = 1000,
        .aux3_disarmed_us = 1000,
        .aux3_armed_us = 2000,
    };
    FlightArmController controller;
    FlightArmOutput output;
    ControlIntent intent = {0};
    FlightArmInput safe = {
        .sensors_ok = 1,
        .msp_ok = 1,
        .throttle_low = 1,
    };

    assert(flight_arm_init(&controller, &config) == 0);
    assert(flight_arm_step(&controller, &safe, 0, &output) == 0);
    assert(output.state == FLIGHT_ARMING_WAIT);
    assert(output.arm == 0 && output.aux3_us == 1000 &&
           output.throttle_us == 1000);
    assert(flight_arm_step(&controller, &safe, 999999, &output) == 0);
    assert(output.state == FLIGHT_ARMING_WAIT && output.arm == 0);
    assert(flight_arm_step(&controller, &safe, 1000000, &output) == 0);
    assert(output.state == FLIGHT_ARMED_IDLE && output.arm == 1 &&
           output.aux3_us == 2000 && output.throttle_us == 1000);
    assert(flight_arm_apply_output(&output, &intent) == 0);
    assert(intent.arm_valid == 1 && intent.arm == 1 &&
           intent.throttle_us_valid == 1 && intent.throttle_us == 1000);

    safe.manual_stop = 1;
    assert(flight_arm_step(&controller, &safe, 1100000, &output) == 0);
    assert(output.state == FLIGHT_ARM_DISARMED && output.arm == 0 &&
           output.aux3_us == 1000 && output.throttle_us == 1000);

    safe.manual_stop = 0;
    safe.msp_ok = 0;
    assert(flight_arm_step(&controller, &safe, 1200000, &output) == 0);
    assert(output.state == FLIGHT_ARM_DISARMED && output.arm == 0);

    puts("flight arm safety state machine PASS");
    return 0;
}
