#include "flight_arm.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    const FlightArmConfig config = {
        .arm_hold_us = 1000000,
        .throttle_low_us = 1000,
        .aux1_disarmed_us = 2000,
        .aux1_armed_us = 1000,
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
    assert(output.arm == 0 && output.aux1_us == 2000 &&
           output.throttle_us == 1000);
    assert(flight_arm_step(&controller, &safe, 999999, &output) == 0);
    assert(output.state == FLIGHT_ARMING_WAIT && output.arm == 0);
    assert(flight_arm_step(&controller, &safe, 1000000, &output) == 0);
    assert(output.state == FLIGHT_ARMED_IDLE && output.arm == 1 &&
           output.aux1_us == 1000 && output.throttle_us == 1000);
    assert(output.force_low_throttle == 1);
    assert(flight_arm_apply_output(&output, &intent) == 0);
    assert(intent.arm_valid == 1 && intent.arm == 1 &&
           intent.throttle_us_valid == 1 && intent.throttle_us == 1000);

    /* Mission throttle remains locked low until explicit authorization. */
    safe.mission_throttle_authorized = 1;
    assert(flight_arm_step(&controller, &safe, 1020000, &output) == 0);
    assert(output.state == FLIGHT_ARMED_IDLE && output.arm == 1 &&
           output.force_low_throttle == 0);
    intent.throttle_us = 1430;
    intent.throttle_us_valid = 1;
    intent.thrust_valid = 0;
    assert(flight_arm_apply_output(&output, &intent) == 0);
    assert(intent.throttle_us_valid == 1 && intent.throttle_us == 1430);

    safe.manual_stop = 1;
    assert(flight_arm_step(&controller, &safe, 1100000, &output) == 0);
    assert(output.state == FLIGHT_ARM_DISARMED && output.arm == 0 &&
           output.aux1_us == 2000 && output.throttle_us == 1000 &&
           output.force_low_throttle == 1);

    safe.manual_stop = 0;
    safe.msp_ok = 0;
    assert(flight_arm_step(&controller, &safe, 1200000, &output) == 0);
    assert(output.state == FLIGHT_ARM_DISARMED && output.arm == 0);

    FlightArmConfig legacy = config;
    legacy.aux1_disarmed_us = 1000;
    legacy.aux1_armed_us = 2000;
    assert(flight_arm_init(&controller, &legacy) == -1);

    puts("flight arm safety state machine PASS");
    return 0;
}
